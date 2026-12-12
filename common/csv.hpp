#pragma once
#include <charconv>
#include <cmath>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>

// Unquoted telemetry CSV. Views borrow the caller's line until parsing ends.
namespace csv {
inline double number(std::string_view field, bool missing = false) {
  constexpr std::string_view whitespace = " \t\r\f\v";
  while (!field.empty() && whitespace.find(field.front()) != whitespace.npos)
    field.remove_prefix(1);
  while (!field.empty() && whitespace.find(field.back()) != whitespace.npos)
    field.remove_suffix(1);
  if (missing && field == "?")
    return std::numeric_limits<double>::quiet_NaN();
  if (field.empty())
    throw std::runtime_error("empty CSV number");
  if (field.size() > 1 && field.front() == '+' && field[1] != '-')
    field.remove_prefix(1);
  double x;
  auto end = field.data() + field.size();
  auto result = std::from_chars(field.data(), end, x);
  if (result.ec != std::errc() || result.ptr != end || !std::isfinite(x))
    throw std::runtime_error("expected finite CSV number");
  return x;
}

// Batch the numbers in one write, keeping the stream's formatting untouched.
template <int precision = 17, class... Values>
void write(std::ostream &out, char end, Values... values) {
  char buffer[32 * sizeof...(values)];
  char *p = buffer;
  for (double v : {static_cast<double>(values)...}) {
    auto number = std::to_chars(p, buffer + sizeof(buffer) - 1, v,
                                std::chars_format::general, precision);
    if (number.ec != std::errc())
      throw std::runtime_error("number formatting error");
    p = number.ptr;
    *p++ = ',';
  }
  p[-1] = end;
  out.write(buffer, p - buffer);
}

struct Row {
  std::string_view text;
  bool empty() const { return text.empty(); }
  std::string_view next() {
    auto token = text.substr(0, text.find(','));
    if (token.empty())
      throw std::runtime_error("missing CSV field");
    text.remove_prefix(token.size());
    if (!text.empty()) {
      text.remove_prefix(1);
      if (empty())
        throw std::runtime_error("trailing CSV separator");
    }
    return token;
  }
  std::string name() { return std::string(next()); }
  double number(bool missing = false) { return csv::number(next(), missing); }
  void finish() const {
    if (!empty())
      throw std::runtime_error("unexpected CSV columns");
  }
};
} // namespace csv
