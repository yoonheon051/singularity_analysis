// 작은 JSON 값 (만들기 + 글자로 쓰기 + 읽기). /singularity/status 를 만들고, 시험에서 기준값 파일을 읽는 데만 쓴다.
// 외부 라이브러리 없이: 숫자는 Python json.dumps 처럼 '가장 짧게 되돌아가는' 형태로 쓴다 (std::to_chars).
#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace singularity
{

class Json
{
public:
  enum class Type { Null, Bool, Number, String, Array, Object };

  Json() = default;                                   // null
  Json(std::nullptr_t) {}                             // NOLINT: null 로 자연스럽게 쓰기 위함
  Json(bool b) : type_(Type::Bool), bool_(b) {}       // NOLINT
  Json(double d) : type_(Type::Number), num_(d) {}    // NOLINT
  Json(int i) : type_(Type::Number), num_(i), int_(true) {}   // NOLINT: 정수는 '5' 로 씀 (Python 과 같게)
  Json(const char * s) : type_(Type::String), str_(s) {}       // NOLINT
  Json(std::string s) : type_(Type::String), str_(std::move(s)) {}  // NOLINT
  template<typename T>
  Json(const std::optional<T> & v) { if (v) { *this = Json(*v); } }  // NOLINT: 없으면 null

  static Json array() { Json j; j.type_ = Type::Array; return j; }
  static Json object() { Json j; j.type_ = Type::Object; return j; }
  static Json array(const std::vector<double> & xs);

  Type type() const { return type_; }
  bool is_null() const { return type_ == Type::Null; }
  bool as_bool() const { return bool_; }
  bool is_int() const { return int_; }
  double as_number() const { return num_; }
  const std::string & as_string() const { return str_; }
  const std::vector<Json> & items() const { return arr_; }
  const std::vector<std::pair<std::string, Json>> & members() const { return obj_; }
  std::size_t size() const { return type_ == Type::Array ? arr_.size() : obj_.size(); }

  Json & push(Json v);                                // 배열에 덧붙이기
  Json & set(const std::string & key, Json v);        // 객체에 넣기 (넣은 순서 유지)
  bool has(const std::string & key) const;
  const Json & operator[](const std::string & key) const;   // 없으면 null
  const Json & operator[](std::size_t i) const;
  std::vector<double> numbers() const;                // 숫자 배열 → vector

  /// JSON 글자열. 숫자가 inf·nan 이면 예외 (Python json.dumps(allow_nan=False) 와 같게)
  std::string dump() const;
  /// JSON 글자열 → 값. 깨졌으면 예외
  static Json parse(const std::string & text);

private:
  void write(std::string & out) const;

  Type type_ = Type::Null;
  bool bool_ = false;
  double num_ = 0.0;
  bool int_ = false;                                  // 정수로 만들었거나 읽었음
  std::string str_;
  std::vector<Json> arr_;
  std::vector<std::pair<std::string, Json>> obj_;
};

/// 숫자 → 같은 값으로 되읽히는 가장 짧은 글자, Python repr 과 비슷한 모양 (1.0 → "1.0", 0.1 → "0.1", inf → "inf")
std::string format_number(double v);

}  // namespace singularity
