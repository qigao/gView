#include "shader_json.hpp"
#include <json_parser.h>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <memory>

namespace gcanvas::shader
{
    namespace
    {
        using Node = std::unique_ptr<json_value_t, decltype(&json_free)>;

        Json read(const json_value_t* node, unsigned depth)
        {
            if (depth > 32) throw Json::Error("shader JSON exceeds the nesting limit");
            switch (json_type(node))
            {
            case JSON_NULL: return nullptr;
            case JSON_BOOL: return bool(json_bool(node));
            case JSON_STRING: return std::string(json_string(node), json_string_len(node));
            case JSON_NUMBER:
            {
                std::size_t length{};
                const auto* start = json_number_text(node, &length);
                std::int64_t integer{};
                const auto result = std::from_chars(start, start + length, integer);
                if (result.ec == std::errc{} && result.ptr == start + length) return integer;
                const auto number = json_number(node);
                if (!std::isfinite(number)) throw Json::Error("Invalid shader number");
                return number;
            }
            case JSON_ARRAY:
            {
                Json::Array values;
                values.reserve(json_array_size(node));
                for (std::size_t i = 0; i < json_array_size(node); ++i)
                    values.push_back(read(json_array_get(node, i), depth + 1));
                return values;
            }
            case JSON_OBJECT:
            {
                Json::Object fields;
                for (std::size_t i = 0; i < json_object_size(node); ++i)
                {
                    std::string key(json_object_key(node, i), json_object_key_len(node, i));
                    if (!fields.emplace(key, read(json_object_value(node, i), depth + 1)).second)
                        throw Json::Error("duplicate JSON key " + key);
                }
                return fields;
            }
            }
            throw Json::Error("Unknown shader JSON type");
        }
    }

    Json::Json(std::initializer_list<Json> items)
    {
        if (items.size() && std::all_of(items.begin(), items.end(), [](const Json& item) {
                return item.is_array() && item.size() == 2 && item[0].is_string();
            }))
        {
            Object fields;
            for (const auto& item : items) fields.emplace(item[0].get<std::string>(), item[1]);
            data_ = std::move(fields);
        }
        else data_ = Array(items);
    }

    Json Json::parse(std::string_view text)
    {
        if (text.empty() || text.find('\0') != text.npos) throw Error("Invalid shader JSON input");
        Node root(json_parse(text.data(), text.size()), json_free);
        if (!root) throw Error("Invalid shader JSON");
        return read(root.get(), 0);
    }

    std::size_t Json::size() const
    {
        if (is_object()) return as<Object>().size();
        if (is_array()) return as<Array>().size();
        return 0;
    }

    const Json* Json::find(std::string_view key) const
    {
        if (!is_object()) return nullptr;
        const auto& fields = as<Object>();
        const auto it = fields.find(key);
        return it == fields.end() ? nullptr : &it->second;
    }

    const Json& Json::at(std::string_view key) const
    {
        if (auto* item = find(key)) return *item;
        throw Error("Missing shader field " + std::string(key));
    }

    std::string Json::dump(int indent) const
    {
        const auto encode = [](auto& self, const Json& value) -> Node {
            Node node(nullptr, json_free);
            if (value.is_object() || value.is_array())
            {
                node.reset(value.is_object() ? json_create_object() : json_create_array());
                if (!node) throw std::bad_alloc();
                if (value.is_object())
                {
                    for (const auto& [key, item] : value.as<Object>())
                    {
                        auto entry = self(self, item);
                        if (!json_object_add_n(node.get(), key.data(), key.size(), entry.get()))
                            throw Error("Cannot serialize shader field");
                        entry.release();
                    }
                }
                else for (const auto& item : value)
                {
                    auto entry = self(self, item);
                    if (!json_array_add_checked(node.get(), entry.get())) throw std::bad_alloc();
                    entry.release();
                }
            }
            else if (value.is_string())
            {
                const auto& s = value.as<std::string>();
                node.reset(json_create_string_n(s.data(), s.size()));
            }
            else if (value.is_boolean()) node.reset(json_create_bool(value.get<bool>()));
            else if (value.is_number_integer()) node.reset(json_create_int64(value.get<std::int64_t>()));
            else if (value.is_number()) node.reset(json_create_number(value.get<double>()));
            else node.reset(json_create_null());
            if (!node) throw std::bad_alloc();
            return node;
        };
        auto root = encode(encode, *this);
        std::size_t length{};
        std::unique_ptr<char, decltype(&json_serialize_free)> text(
            indent < 0 ? json_serialize(root.get(), &length) : json_serialize_pretty(root.get(), &length),
            json_serialize_free);
        if (!text) throw Error("Cannot serialize shader JSON");
        return std::string(text.get(), length);
    }
}
