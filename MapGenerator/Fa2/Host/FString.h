#pragma once
// ============================================================================
// Fa2\Host\FString.h - host replacement for FA2pp's FString / FString_view.
//
// FA2pp's FString is an MFC CString descendant; the port only needs the string
// operations the copied FA2sp sources call, so this is a std::string-backed
// class with the same method names and semantics (ATL/MFC conventions:
// 0-based Find returning -1, Left/Right/Mid clamped, MakeLower/MakeUpper
// in place, Format = printf).  Nothing here is a stub: every method that the
// Fa2 sources use is implemented.
// ============================================================================

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>

class FString_view;

class FString
{
public:
    FString() = default;
    FString(const char* text) : text_(text ? text : "") {}
    FString(const std::string& text) : text_(text) {}
    FString(std::string&& text) : text_(std::move(text)) {}
    FString(const FString&) = default;
    FString(FString&&) noexcept = default;
    FString(char c, int count) : text_(static_cast<size_t>(count < 0 ? 0 : count), c) {}

    FString& operator=(const char* text)
    {
        text_ = text ? text : "";
        return *this;
    }
    FString& operator=(const FString&) = default;
    FString& operator=(FString&&) noexcept = default;
    FString& operator=(const std::string& text)
    {
        text_ = text;
        return *this;
    }

    // ---- conversion -------------------------------------------------------
    const char* c_str() const { return text_.c_str(); }
    const char* GetBuffer() const { return text_.c_str(); }
    int GetLength() const { return static_cast<int>(text_.size()); }
    bool IsEmpty() const { return text_.empty(); }
    void Empty() { text_.clear(); }
    const std::string& str() const { return text_; }
    std::string& str() { return text_; }
    operator const std::string&() const { return text_; }

    // ---- modification -----------------------------------------------------
    void SetAt(int index, char c)
    {
        if (index >= 0 && static_cast<size_t>(index) < text_.size())
            text_[static_cast<size_t>(index)] = c;
    }
    FString& MakeLower()
    {
        for (char& c : text_)
            if (c >= 'A' && c <= 'Z')
                c = static_cast<char>(c - 'A' + 'a');
        return *this;
    }
    FString& MakeUpper()
    {
        for (char& c : text_)
            if (c >= 'a' && c <= 'z')
                c = static_cast<char>(c - 'a' + 'A');
        return *this;
    }
    FString& Trim()
    {
        const size_t first = text_.find_first_not_of(" \t\r\n");
        const size_t last = text_.find_last_not_of(" \t\r\n");
        if (first == std::string::npos)
            text_.clear();
        else
            text_ = text_.substr(first, last - first + 1);
        return *this;
    }
    FString& TrimLeft()
    {
        const size_t first = text_.find_first_not_of(" \t\r\n");
        text_.erase(0, first == std::string::npos ? text_.size() : first);
        return *this;
    }
    FString& TrimRight()
    {
        const size_t last = text_.find_last_not_of(" \t\r\n");
        text_.erase(last == std::string::npos ? 0 : last + 1);
        return *this;
    }
    void Append(const FString& other) { text_ += other.text_; }

    // ---- extraction (MFC semantics) --------------------------------------
    FString Left(int count) const
    {
        if (count <= 0)
            return FString();
        return FString(text_.substr(0, static_cast<size_t>(count)));
    }
    FString Right(int count) const
    {
        if (count <= 0)
            return FString();
        if (static_cast<size_t>(count) >= text_.size())
            return *this;
        return FString(text_.substr(text_.size() - static_cast<size_t>(count)));
    }
    FString Mid(int first, int count = -1) const
    {
        if (first < 0 || static_cast<size_t>(first) >= text_.size())
            return FString();
        const size_t start = static_cast<size_t>(first);
        if (count < 0)
            return FString(text_.substr(start));
        return FString(text_.substr(start, static_cast<size_t>(count)));
    }

    // 0-based, -1 when absent.  FA2sp calls Find("ActiveAnim") == -1.
    int Find(const char* needle) const
    {
        const size_t at = text_.find(needle);
        return at == std::string::npos ? -1 : static_cast<int>(at);
    }
    int Find(char needle) const
    {
        const size_t at = text_.find(needle);
        return at == std::string::npos ? -1 : static_cast<int>(at);
    }
    int ReverseFind(char needle) const
    {
        const size_t at = text_.rfind(needle);
        return at == std::string::npos ? -1 : static_cast<int>(at);
    }
    bool ends_with(const char* suffix) const
    {
        const size_t length = std::strlen(suffix);
        return text_.size() >= length && text_.compare(text_.size() - length, length, suffix) == 0;
    }

    // MFC CString::Format - printf into the string.
    void Format(const char* format, ...)
    {
        char buffer[2048];
        va_list args;
        va_start(args, format);
        const int written = std::vsnprintf(buffer, sizeof(buffer), format, args);
        va_end(args);
        if (written < 0)
            text_.clear();
        else if (static_cast<size_t>(written) < sizeof(buffer))
            text_.assign(buffer, static_cast<size_t>(written));
        else
        {
            std::string big(static_cast<size_t>(written) + 1, '\0');
            va_start(args, format);
            std::vsnprintf(&big[0], big.size(), format, args);
            va_end(args);
            big.resize(static_cast<size_t>(written));
            text_ = std::move(big);
        }
    }

    // ---- operators --------------------------------------------------------
    FString& operator+=(const FString& other)
    {
        text_ += other.text_;
        return *this;
    }
    FString& operator+=(const char* other)
    {
        text_ += other ? other : "";
        return *this;
    }
    FString& operator+=(char other)
    {
        text_ += other;
        return *this;
    }
    bool operator==(const FString& other) const { return text_ == other.text_; }
    bool operator==(const char* other) const { return text_ == (other ? other : ""); }
    bool operator!=(const FString& other) const { return !(*this == other); }
    bool operator!=(const char* other) const { return !(*this == other); }
    bool operator<(const FString& other) const { return text_ < other.text_; }
    char operator[](int index) const
    {
        return index >= 0 && static_cast<size_t>(index) < text_.size() ? text_[static_cast<size_t>(index)] : '\0';
    }

private:
    std::string text_;
};

inline FString operator+(const FString& a, const FString& b)
{
    FString out(a);
    out += b;
    return out;
}
inline FString operator+(const FString& a, const char* b)
{
    FString out(a);
    out += b;
    return out;
}
inline FString operator+(const char* a, const FString& b)
{
    FString out(a);
    out += b;
    return out;
}

// FString_view is FA2pp's non-owning view over an FString; the port only reads
// through it, so a std::string_view with an implicit FString conversion is
// enough and keeps the call sites unchanged.
class FString_view
{
public:
    FString_view() = default;
    FString_view(const FString& text) : view_(text.str()) {}
    FString_view(const char* text) : view_(text ? text : "") {}
    FString_view(std::string_view text) : view_(text) {}

    FString_view& operator=(const FString& text)
    {
        view_ = text.str();
        return *this;
    }
    const char* data() const { return view_.data(); }
    int size() const { return static_cast<int>(view_.size()); }
    bool empty() const { return view_.empty(); }
    std::string_view view() const { return view_; }
    FString ToString() const { return FString(std::string(view_)); }
    operator std::string_view() const { return view_; }

private:
    std::string_view view_;
};
