// Minimal JSON: a parser for config and goals, and a writer for the JSON views.
#pragma once
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace px {

struct Json {
    enum Type { Null, Bool, Number, String, Array, Object } type = Null;
    bool b = false;
    double num = 0;
    std::string str;
    std::vector<Json> arr;
    std::map<std::string, Json> obj;

    const Json* get(const std::string& k) const {
        if (type != Object) return nullptr;
        auto it = obj.find(k);
        return it == obj.end() ? nullptr : &it->second;
    }
    double number(const std::string& k, double def) const {
        const Json* j = get(k);
        return j && j->type == Number ? j->num : (j && j->type == Bool ? (j->b ? 1 : 0) : def);
    }
    bool boolean(const std::string& k, bool def) const {
        const Json* j = get(k);
        return j && j->type == Bool ? j->b : (j && j->type == Number ? j->num != 0 : def);
    }
    std::string string(const std::string& k, const std::string& def) const {
        const Json* j = get(k);
        return j && j->type == String ? j->str : def;
    }

    static bool parse(const char* text, Json& out, std::string* err = nullptr) {
        const char* p = text;
        bool ok = parse_value(p, out);
        skip(p);
        if (ok && *p) ok = false;
        if (!ok && err) *err = std::string("json parse error near: ") + std::string(p).substr(0, 24);
        return ok;
    }

private:
    static void skip(const char*& p) {
        while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') p++;
    }
    static bool parse_string(const char*& p, std::string& s) {
        if (*p != '"') return false;
        p++;
        while (*p && *p != '"') {
            if (*p == '\\') {
                p++;
                switch (*p) {
                    case 'n': s += '\n'; break;
                    case 't': s += '\t'; break;
                    case 'r': s += '\r'; break;
                    case 'b': s += '\b'; break;
                    case 'f': s += '\f'; break;
                    case 'u': {  // keep ASCII range, replace others
                        unsigned v = (unsigned)std::strtoul(std::string(p + 1, 4).c_str(), nullptr, 16);
                        s += v < 128 ? (char)v : '?';
                        p += 4;
                        break;
                    }
                    case 0: return false;
                    default: s += *p;
                }
                p++;
            } else {
                s += *p++;
            }
        }
        if (*p != '"') return false;
        p++;
        return true;
    }
    static bool parse_value(const char*& p, Json& v) {
        skip(p);
        if (*p == '{') {
            v.type = Object;
            p++;
            skip(p);
            if (*p == '}') { p++; return true; }
            while (true) {
                skip(p);
                std::string k;
                if (!parse_string(p, k)) return false;
                skip(p);
                if (*p != ':') return false;
                p++;
                Json child;
                if (!parse_value(p, child)) return false;
                v.obj[k] = std::move(child);
                skip(p);
                if (*p == ',') { p++; continue; }
                if (*p == '}') { p++; return true; }
                return false;
            }
        }
        if (*p == '[') {
            v.type = Array;
            p++;
            skip(p);
            if (*p == ']') { p++; return true; }
            while (true) {
                Json child;
                if (!parse_value(p, child)) return false;
                v.arr.push_back(std::move(child));
                skip(p);
                if (*p == ',') { p++; continue; }
                if (*p == ']') { p++; return true; }
                return false;
            }
        }
        if (*p == '"') { v.type = String; return parse_string(p, v.str); }
        if (!std::strncmp(p, "true", 4)) { v.type = Bool; v.b = true; p += 4; return true; }
        if (!std::strncmp(p, "false", 5)) { v.type = Bool; v.b = false; p += 5; return true; }
        if (!std::strncmp(p, "null", 4)) { v.type = Null; p += 4; return true; }
        char* end = nullptr;
        double d = std::strtod(p, &end);
        if (end == p) return false;
        v.type = Number;
        v.num = d;
        p = end;
        return true;
    }
};

// Streaming writer: JW w; w.obj(); w.key("a").num(1); w.end(); w.s
struct JW {
    std::string s;
    std::vector<bool> first;
    JW& sep() {
        if (!first.empty()) {
            if (!first.back()) s += ',';
            first.back() = false;
        }
        return *this;
    }
    JW& obj() { sep(); s += '{'; first.push_back(true); return *this; }
    JW& arr() { sep(); s += '['; first.push_back(true); return *this; }
    JW& end_obj() { s += '}'; first.pop_back(); return *this; }
    JW& end_arr() { s += ']'; first.pop_back(); return *this; }
    JW& key(const char* k) {
        sep();
        s += '"'; s += k; s += "\":";
        if (!first.empty()) first.back() = true;  // value follows without a comma
        return *this;
    }
    JW& num(double v, int prec = 6) {
        sep();
        if (!std::isfinite(v)) { s += "null"; return *this; }
        char buf[48];
        std::snprintf(buf, sizeof buf, "%.*g", prec, v);
        s += buf;
        return *this;
    }
    JW& integer(long long v) { sep(); s += std::to_string(v); return *this; }
    JW& boolean(bool v) { sep(); s += v ? "true" : "false"; return *this; }
    JW& null() { sep(); s += "null"; return *this; }
    JW& str(const std::string& v) {
        sep();
        s += '"';
        for (char c : v) {
            if (c == '"' || c == '\\') { s += '\\'; s += c; }
            else if (c == '\n') s += "\\n";
            else if ((unsigned char)c < 0x20) s += ' ';
            else s += c;
        }
        s += '"';
        return *this;
    }
    JW& raw(const std::string& v) { sep(); s += v; return *this; }
};

std::string base64_encode(const uint8_t* data, size_t n);

}  // namespace px
