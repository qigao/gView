#pragma once
#include <cstdint>
#include <initializer_list>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace gcanvas::shader
{
    // Internal manifest values. Sorted keys give the compiler and runtime
    // the same canonical byte order when hashing shader provenance.
    class Json
    {
    public:
        using Array = std::vector<Json>;
        using Object = std::map<std::string, Json, std::less<>>;
        struct Error : std::runtime_error { using std::runtime_error::runtime_error; };

        Json() = default;
        Json(std::nullptr_t) {}
        Json(bool v) : data_(v) {}
        Json(const char* v) : data_(std::string(v)) {}
        Json(std::string v) : data_(std::move(v)) {}
        Json(std::string_view v) : data_(std::string(v)) {}
        Json(double v) : data_(v) {}
        template<class T, std::enable_if_t<std::is_integral_v<T>, int> = 0>
        Json(T v) : data_(static_cast<std::int64_t>(v)) {}
        Json(Array a) : data_(std::move(a)) {}
        Json(Object o) : data_(std::move(o)) {}
        Json(const std::vector<std::string>& v) : data_(Array(v.begin(), v.end())) {}
        Json(std::initializer_list<Json> items);

        static Json parse(std::string_view text);
        std::string dump(int indent = -1) const;
        static Json array() { return Array{}; }
        static Json object() { return Object{}; }
        bool is_object() const { return std::holds_alternative<Object>(data_); }
        bool is_array() const { return std::holds_alternative<Array>(data_); }
        bool is_boolean() const { return std::holds_alternative<bool>(data_); }
        bool is_number_integer() const { return std::holds_alternative<std::int64_t>(data_); }
        bool is_number_unsigned() const { return is_number_integer() && get<std::int64_t>() >= 0; }
        bool is_number() const { return is_number_integer() || std::holds_alternative<double>(data_); }
        bool is_string() const { return std::holds_alternative<std::string>(data_); }
        std::size_t size() const;
        bool empty() const { return !size(); }
        const Json* find(std::string_view key) const;
        bool contains(std::string_view key) const { return find(key) != nullptr; }
        const Json& at(std::string_view key) const;
        Json& at(std::string_view key) { return const_cast<Json&>(std::as_const(*this).at(key)); }
        const Json& at(std::size_t i) const { return as<Array>().at(i); }
        const Json& operator[](std::size_t i) const { return at(i); }
        Json& operator[](const std::string& key) { return std::get<Object>(data_)[key]; }
        void push_back(Json item) { std::get<Array>(data_).push_back(std::move(item)); }
        Object& members() { return std::get<Object>(data_); }
        auto begin() const { return as<Array>().begin(); }
        auto end() const { return as<Array>().end(); }
        bool operator==(const Json& rhs) const { return data_ == rhs.data_; }
        bool operator!=(const Json& rhs) const { return !(*this == rhs); }
        template<class T> T get() const
        {
            if constexpr (std::is_floating_point_v<T>)
                return is_number_integer() ? T(as<std::int64_t>()) : T(as<double>());
            else if constexpr (std::is_same_v<T, std::uint64_t>)
            {
                if (!is_number_unsigned()) throw Error("Expected nonnegative shader integer");
                return static_cast<T>(as<std::int64_t>());
            }
            else return as<T>();
        }
    private:
        template<class T> const T& as() const
        {
            if (const auto* value = std::get_if<T>(&data_)) return *value;
            throw Error("Unexpected shader JSON type");
        }
        std::variant<std::nullptr_t, bool, std::int64_t, double, std::string, Array, Object> data_;
    };
}
