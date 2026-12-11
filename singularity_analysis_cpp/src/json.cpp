#include "singularity_analysis_cpp/json.hpp"

#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace singularity
{

namespace
{
const Json kNull;

void write_string(std::string & out, const std::string & s)
{
  out += '"';
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out += static_cast<char>(c);   // UTF-8 은 그대로
        }
    }
  }
  out += '"';
}

class Parser
{
public:
  explicit Parser(const std::string & t) : t_(t) {}

  Json run()
  {
    Json v = value();
    ws();
    if (i_ != t_.size()) {fail("뒤에 남은 글자");}
    return v;
  }

private:
  [[noreturn]] void fail(const char * what) const
  {
    throw std::runtime_error(std::string("JSON 읽기 실패: ") + what + " (위치 " + std::to_string(i_) + ")");
  }

  void ws()
  {
    while (i_ < t_.size() && (t_[i_] == ' ' || t_[i_] == '\n' || t_[i_] == '\r' || t_[i_] == '\t')) {++i_;}
  }

  bool eat(const char * word)
  {
    std::size_t n = std::char_traits<char>::length(word);
    if (t_.compare(i_, n, word) == 0) {i_ += n; return true;}
    return false;
  }

  Json value()
  {
    ws();
    if (i_ >= t_.size()) {fail("값이 없음");}
    char c = t_[i_];
    if (c == '{') {return object();}
    if (c == '[') {return array();}
    if (c == '"') {return Json(string());}
    if (eat("null")) {return Json();}
    if (eat("true")) {return Json(true);}
    if (eat("false")) {return Json(false);}
    if (eat("NaN")) {return Json(std::nan(""));}
    if (eat("Infinity")) {return Json(HUGE_VAL);}
    if (eat("-Infinity")) {return Json(-HUGE_VAL);}
    return number();
  }

  Json object()
  {
    Json o = Json::object();
    ++i_;
    ws();
    if (i_ < t_.size() && t_[i_] == '}') {++i_; return o;}
    while (true) {
      ws();
      if (i_ >= t_.size() || t_[i_] != '"') {fail("열쇠가 필요함");}
      std::string key = string();
      ws();
      if (i_ >= t_.size() || t_[i_] != ':') {fail("':' 가 필요함");}
      ++i_;
      o.set(key, value());
      ws();
      if (i_ < t_.size() && t_[i_] == ',') {++i_; continue;}
      if (i_ < t_.size() && t_[i_] == '}') {++i_; return o;}
      fail("',' 또는 '}' 가 필요함");
    }
  }

  Json array()
  {
    Json a = Json::array();
    ++i_;
    ws();
    if (i_ < t_.size() && t_[i_] == ']') {++i_; return a;}
    while (true) {
      a.push(value());
      ws();
      if (i_ < t_.size() && t_[i_] == ',') {++i_; continue;}
      if (i_ < t_.size() && t_[i_] == ']') {++i_; return a;}
      fail("',' 또는 ']' 가 필요함");
    }
  }

  std::string string()
  {
    std::string s;
    ++i_;   // 여는 "
    while (i_ < t_.size() && t_[i_] != '"') {
      char c = t_[i_++];
      if (c != '\\') {s += c; continue;}
      if (i_ >= t_.size()) {fail("끝나지 않은 이스케이프");}
      char e = t_[i_++];
      switch (e) {
        case '"': s += '"'; break;
        case '\\': s += '\\'; break;
        case '/': s += '/'; break;
        case 'n': s += '\n'; break;
        case 'r': s += '\r'; break;
        case 't': s += '\t'; break;
        case 'b': s += '\b'; break;
        case 'f': s += '\f'; break;
        case 'u': {
          if (i_ + 4 > t_.size()) {fail("짧은 \\u");}
          unsigned cp = std::stoul(t_.substr(i_, 4), nullptr, 16);
          i_ += 4;
          // BMP 만 (이 패키지의 JSON 에는 충분). UTF-8 로
          if (cp < 0x80) {
            s += static_cast<char>(cp);
          } else if (cp < 0x800) {
            s += static_cast<char>(0xC0 | (cp >> 6));
            s += static_cast<char>(0x80 | (cp & 0x3F));
          } else {
            s += static_cast<char>(0xE0 | (cp >> 12));
            s += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            s += static_cast<char>(0x80 | (cp & 0x3F));
          }
          break;
        }
        default: fail("모르는 이스케이프");
      }
    }
    if (i_ >= t_.size()) {fail("끝나지 않은 글자열");}
    ++i_;   // 닫는 "
    return s;
  }

  Json number()
  {
    std::size_t start = i_;
    while (i_ < t_.size() && (std::isdigit(static_cast<unsigned char>(t_[i_])) || t_[i_] == '-' || t_[i_] == '+' ||
      t_[i_] == '.' || t_[i_] == 'e' || t_[i_] == 'E'))
    {
      ++i_;
    }
    if (start == i_) {fail("숫자가 아님");}
    std::string s = t_.substr(start, i_ - start);
    std::size_t used = 0;
    double v = std::stod(s, &used);
    if (used != s.size()) {fail("숫자 형식");}
    bool integral = s.find_first_of(".eE") == std::string::npos && std::abs(v) < 2147483648.0;
    return integral ? Json(static_cast<int>(v)) : Json(v);
  }

  const std::string & t_;
  std::size_t i_ = 0;
};
}  // namespace

std::string format_number(double v)
{
  if (std::isnan(v)) {return "nan";}
  if (std::isinf(v)) {return v > 0 ? "inf" : "-inf";}
  char buf[64];
  auto res = std::to_chars(buf, buf + sizeof(buf), v);   // 가장 짧게 되돌아가는 표현 (Python repr 과 같은 숫자)
  std::string s(buf, res.ptr);
  // Python repr 처럼: 정수꼴이면 ".0" 을 붙이고, 지수는 'e-05' 처럼 두 자리 이상
  auto e = s.find('e');
  std::string mant = e == std::string::npos ? s : s.substr(0, e);
  std::string exp = e == std::string::npos ? "" : s.substr(e + 1);
  if (exp.empty()) {
    if (mant.find('.') == std::string::npos) {mant += ".0";}
    return mant;
  }
  char sign = '+';
  if (exp[0] == '-' || exp[0] == '+') {sign = exp[0]; exp = exp.substr(1);}
  if (exp.size() < 2) {exp = "0" + exp;}
  return mant + "e" + sign + exp;
}

Json Json::array(const std::vector<double> & xs)
{
  Json a = array();
  for (double x : xs) {a.push(x);}
  return a;
}

Json & Json::push(Json v)
{
  if (type_ == Type::Null) {type_ = Type::Array;}
  arr_.push_back(std::move(v));
  return arr_.back();
}

Json & Json::set(const std::string & key, Json v)
{
  if (type_ == Type::Null) {type_ = Type::Object;}
  for (auto & kv : obj_) {
    if (kv.first == key) {kv.second = std::move(v); return kv.second;}
  }
  obj_.emplace_back(key, std::move(v));
  return obj_.back().second;
}

bool Json::has(const std::string & key) const
{
  for (const auto & kv : obj_) {
    if (kv.first == key) {return true;}
  }
  return false;
}

const Json & Json::operator[](const std::string & key) const
{
  for (const auto & kv : obj_) {
    if (kv.first == key) {return kv.second;}
  }
  return kNull;
}

const Json & Json::operator[](std::size_t i) const
{
  return i < arr_.size() ? arr_[i] : kNull;
}

std::vector<double> Json::numbers() const
{
  std::vector<double> v;
  v.reserve(arr_.size());
  for (const auto & x : arr_) {v.push_back(x.as_number());}
  return v;
}

std::string Json::dump() const
{
  std::string out;
  write(out);
  return out;
}

void Json::write(std::string & out) const
{
  switch (type_) {
    case Type::Null: out += "null"; break;
    case Type::Bool: out += bool_ ? "true" : "false"; break;
    case Type::Number:
      if (!std::isfinite(num_)) {throw std::invalid_argument("JSON 에 inf·nan 은 넣을 수 없음");}
      if (int_) {
        out += std::to_string(static_cast<long long>(num_));
      } else {
        out += format_number(num_);
      }
      break;
    case Type::String: write_string(out, str_); break;
    case Type::Array:
      out += '[';
      for (std::size_t i = 0; i < arr_.size(); ++i) {
        if (i) {out += ", ";}
        arr_[i].write(out);
      }
      out += ']';
      break;
    case Type::Object:
      out += '{';
      for (std::size_t i = 0; i < obj_.size(); ++i) {
        if (i) {out += ", ";}
        write_string(out, obj_[i].first);
        out += ": ";
        obj_[i].second.write(out);
      }
      out += '}';
      break;
  }
}

Json Json::parse(const std::string & text)
{
  return Parser(text).run();
}

}  // namespace singularity
