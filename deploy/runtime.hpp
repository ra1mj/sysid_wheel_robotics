#pragma once

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <onnxruntime_cxx_api.h>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sysid {

struct Port {
  std::string name;
  size_t size;
};

// One instance per stream. External observations are flattened in inputs()
// order. Outputs include memory and step mode for diagnostics.
class Runtime {
  struct Group {
    std::vector<Port> ports;
    std::vector<const char *> names;
    std::vector<Ort::Value> tensors;
    std::map<std::string, size_t> memory;

    void bind(Ort::Session &session, bool input, OrtAllocator *alloc) {
      const auto count =
          input ? session.GetInputCount() : session.GetOutputCount();
      const std::string suffix = input ? ".in" : ".out";
      for (size_t i = 0; i < count; ++i) {
        const auto key = input ? session.GetInputNameAllocated(i, alloc)
                               : session.GetOutputNameAllocated(i, alloc);
        std::string name = key.get();
        if (name.empty() ||
            name.find_first_of(" ,\t\r\n\"[]") != std::string::npos ||
            std::any_of(ports.begin(), ports.end(),
                        [&](const Port &p) { return name == p.name; }))
          throw std::runtime_error("invalid or duplicate tensor name: " + name);
        const auto type =
            input ? session.GetInputTypeInfo(i) : session.GetOutputTypeInfo(i);
        if (type.GetONNXType() != ONNX_TYPE_TENSOR)
          throw std::runtime_error("expected tensor: " + name);
        const auto info = type.GetTensorTypeAndShapeInfo();
        const auto shape = info.GetShape();
        const bool control =
            name == (input ? "ctx.step_count" : "ctx.step_mode");
        if (name == "ctx.step_count" || name == "ctx.step_mode") {
          if (!control ||
              info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_INT32 ||
              !(shape.empty() || (shape.size() == 1 && shape[0] == 1)))
            throw std::runtime_error(
                "expected int32 scalar in correct direction: " + name);
        } else if (info.GetElementType() !=
                       ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
                   shape.empty() || shape.front() != 1 ||
                   std::any_of(shape.begin(), shape.end(),
                               [](int64_t n) { return n <= 0; })) {
          throw std::runtime_error("expected static batch-one float tensor: " +
                                   name);
        }
        if (name.rfind("memory.", 0) == 0) {
          if (name.size() <= 7 + suffix.size() ||
              name.compare(name.size() - suffix.size(), suffix.size(),
                           suffix) ||
              name.find("..") != std::string::npos)
            throw std::runtime_error("invalid memory port: " + name);
          memory.emplace(name.substr(0, name.size() - suffix.size()), i);
        }
        ports.push_back({name, info.GetElementCount()});
        tensors.push_back(Ort::Value::CreateTensor(
            alloc, shape.data(), shape.size(), info.GetElementType()));
      }
      // Take pointers only after all strings have reached their final location.
      for (const auto &p : ports)
        names.push_back(p.name.c_str());
    }
  };

  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "sysid"};
  Ort::Session session_{nullptr};
  Group in_, out_;
  std::vector<Port> external_, memory_;
  std::vector<size_t> sources_;
  std::vector<std::pair<size_t, size_t>> feedback_;
  size_t width_ = 0;
  double dt_ = 0, last_ = 0;
  bool started_ = false;
  std::string role_, channel_;
  int32_t *counter_ = nullptr;
  std::vector<double> result_;

public:
  Runtime(const std::string &path, const std::string &robot,
          const std::string &version) {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    session_ = Ort::Session(env_, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions alloc;
    const auto metadata = session_.GetModelMetadata();
    auto get = [&](const char *key) {
      auto p = metadata.LookupCustomMetadataMapAllocated(key, alloc);
      if (!p || !*p)
        throw std::runtime_error(std::string("missing metadata: ") + key);
      return std::string(p.get());
    };
    if (get("sysid.robot") != robot)
      throw std::runtime_error("robot mismatch");
    if (version.empty() || version.front() == '0' ||
        version.find_first_not_of("0123456789") != std::string::npos ||
        get("sysid.version") != version)
      throw std::runtime_error("invalid or mismatched version");
    role_ = get("sysid.role");
    if (role_ == "observer")
      channel_ = get("sysid.channel");
    else if (role_ != "policy" && role_ != "preprocessor")
      throw std::runtime_error("unrecognized graph role");
    const auto dt = get("sysid.dt");
    auto parsed = std::from_chars(dt.data(), dt.data() + dt.size(), dt_);
    if (parsed.ec != std::errc() || parsed.ptr != dt.data() + dt.size() ||
        !std::isfinite(dt_) || dt_ <= 0)
      throw std::runtime_error("invalid sysid.dt");

    in_.bind(session_, true, alloc);
    out_.bind(session_, false, alloc);
    for (size_t i = 0; i < in_.ports.size(); ++i) {
      const auto &p = in_.ports[i];
      if (p.name == "ctx.step_count")
        counter_ = in_.tensors[i].GetTensorMutableData<int32_t>();
      else if (p.name.rfind("memory.", 0) != 0) {
        external_.push_back(p);
        sources_.push_back(i);
        width_ += p.size;
      }
    }
    if (external_.empty() || out_.ports.empty())
      throw std::runtime_error("missing external input or output");
    if (in_.memory.size() != out_.memory.size())
      throw std::runtime_error("unpaired memory");
    for (const auto &[key, i] : in_.memory) {
      auto j = out_.memory.find(key);
      if (j == out_.memory.end() ||
          in_.tensors[i].GetTensorTypeAndShapeInfo().GetShape() !=
              out_.tensors[j->second].GetTensorTypeAndShapeInfo().GetShape())
        throw std::runtime_error("missing or mismatched memory: " + key);
      feedback_.emplace_back(i, j->second);
    }
    // Pair by name, but expose seed columns in the original graph input order.
    std::sort(feedback_.begin(), feedback_.end());
    for (const auto &pair : feedback_)
      memory_.push_back(in_.ports[pair.first]);
    size_t total = 0;
    for (const auto &p : outputs())
      total += p.size;
    result_.resize(total);
    reset();
  }

  double dt() const { return dt_; }
  const std::string &role() const { return role_; }
  const std::string &channel() const { return channel_; }
  const std::vector<Port> &inputs() const { return external_; }
  const std::vector<Port> &outputs() const { return out_.ports; }

  const std::vector<Port> &memory_inputs() const { return memory_; }

  void reset() { resetImpl(nullptr); }

  void reset(const std::vector<float> &memory) {
    size_t width = 0;
    for (const auto &p : memory_)
      width += p.size;
    if (memory.size() != width ||
        !std::all_of(memory.begin(), memory.end(),
                     [](float x) { return std::isfinite(x); }))
      throw std::runtime_error("wrong initial state width or nonfinite value");
    resetImpl(memory.data());
  }

private:
  void resetImpl(const float *seed) {
    started_ = false;
    if (counter_)
      *counter_ = 0;
    for (const auto &pair : feedback_) {
      size_t i = pair.first;
      auto *target = in_.tensors[i].GetTensorMutableData<float>();
      size_t n = in_.ports[i].size;
      if (seed) {
        std::copy_n(seed, n, target);
        seed += n;
      } else {
        std::fill_n(target, n, 0.f);
      }
    }
  }

public:
  // The returned buffer is reused on the next call. Advance state only after
  // validating every output, including inactive or diagnostic channels.
  const std::vector<double> &step(double time,
                                  const std::vector<float> &observations) {
    if (!std::isfinite(time) ||
        (started_ && (time <= last_ ||
                      std::abs((time - last_) / dt_ - 1.) > .05 + 1e-12)))
      throw std::runtime_error("timestamp out of order or outside 5% of sysid.dt");
    if (observations.size() != width_ ||
        !std::all_of(observations.begin(), observations.end(),
                     [](float x) { return std::isfinite(x); }))
      throw std::runtime_error("wrong observation width or nonfinite input");
    if (counter_ && *counter_ == std::numeric_limits<int32_t>::max())
      throw std::runtime_error("step counter exhausted");
    size_t off = 0;
    for (size_t i : sources_) {
      size_t n = in_.ports[i].size;
      std::copy_n(observations.data() + off, n,
                  in_.tensors[i].GetTensorMutableData<float>());
      off += n;
    }
    session_.Run(Ort::RunOptions{nullptr}, in_.names.data(), in_.tensors.data(),
                 in_.names.size(), out_.names.data(), out_.tensors.data(),
                 out_.names.size());
    off = 0;
    for (size_t j = 0; j < outputs().size(); ++j) {
      const auto &p = outputs()[j];
      if (p.name == "ctx.step_mode") {
        auto mode = *out_.tensors[j].GetTensorData<int32_t>();
        if (mode != 1 && mode != 2)
          throw std::runtime_error("invalid ctx.step_mode");
        result_[off++] = mode;
      } else {
        const auto *x = out_.tensors[j].GetTensorData<float>();
        for (size_t k = 0; k < p.size; ++k) {
          if (!std::isfinite(x[k]))
            throw std::runtime_error("nonfinite output: " + p.name);
          result_[off++] = x[k];
        }
      }
    }
    for (auto [i, j] : feedback_)
      std::copy_n(out_.tensors[j].GetTensorData<float>(), in_.ports[i].size,
                  in_.tensors[i].GetTensorMutableData<float>());
    if (counter_)
      ++*counter_;
    last_ = time;
    started_ = true;
    return result_;
  }
};

} // namespace sysid
