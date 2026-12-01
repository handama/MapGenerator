#pragma once
// ============================================================================
// MapRenderIni.h - a small in-memory INI, header-only.
//
// Used for the text AssetLayer::ReadIni hands back (rulesmd.ini, artmd.ini,
// urbanmd.ini, the map itself).  Section/key names are case-insensitive; key
// order inside a section is preserved, which the tile-set walk relies on.
// ============================================================================

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <vector>

namespace mrender
{
class IniFile
{
public:
    void Parse(std::string_view text)
    {
        sections_.clear();
        sectionNames_.clear();
        lookup_.clear();
        std::string section;
        size_t pos = 0;
        while (pos <= text.size())
        {
            size_t end = text.find('\n', pos);
            if (end == std::string_view::npos)
                end = text.size();
            std::string_view line = text.substr(pos, end - pos);
            pos = end + 1;
            if (!line.empty() && line.back() == '\r')
                line.remove_suffix(1);
            const size_t first = line.find_first_not_of(" \t");
            if (first == std::string_view::npos)
                continue;
            if (line[first] == ';' || line[first] == '#')
                continue;
            if (line[first] == '[')
            {
                const size_t close = line.find(']', first);
                if (close == std::string_view::npos)
                    continue;
                section.assign(line.substr(first + 1, close - first - 1));
                const std::string key = Upper(section);
                if (lookup_.find(key) == lookup_.end())
                {
                    lookup_[key] = sections_.size();
                    sections_.push_back(Section{ section, {} });
                    sectionNames_.push_back(section);
                }
                continue;
            }
            const size_t eq = line.find('=', first);
            if (eq == std::string_view::npos || section.empty())
                continue;
            std::string name(line.substr(first, eq - first));
            while (!name.empty() && (name.back() == ' ' || name.back() == '\t'))
                name.pop_back();
            size_t valueStart = eq + 1;
            while (valueStart < line.size() && (line[valueStart] == ' ' || line[valueStart] == '\t'))
                ++valueStart;
            std::string value(line.substr(valueStart));
            // An inline ";comment" is part of the INI grammar (art.ini relies on
            // it: "Image=BRIDGE1      ;26 & 27 are the same art").  A ';' only
            // starts a comment after whitespace, so values such as "0;1" keep it.
            for (size_t scan = 0; scan < value.size(); ++scan)
            {
                if (value[scan] != ';')
                    continue;
                if (scan > 0 && value[scan - 1] != ' ' && value[scan - 1] != '\t')
                    continue;
                value.resize(scan);
                while (!value.empty() && (value.back() == ' ' || value.back() == '\t'))
                    value.pop_back();
                break;
            }
            Section& target = sections_[SectionIndex(section)];
            target.values.push_back(std::make_pair(name, value));
            target.map[Upper(name)] = value;
        }
    }

    bool HasSection(std::string_view name) const { return FindSection(name) >= 0; }

    const std::string* Get(std::string_view section, std::string_view key) const
    {
        const int index = FindSection(section);
        if (index < 0)
            return nullptr;
        const Section& target = sections_[static_cast<size_t>(index)];
        const auto it = target.map.find(Upper(std::string(key)));
        return it == target.map.end() ? nullptr : &it->second;
    }

    std::string String(std::string_view section, std::string_view key, std::string fallback = std::string()) const
    {
        const std::string* value = Get(section, key);
        return value ? *value : fallback;
    }

    int Int(std::string_view section, std::string_view key, int fallback = 0) const
    {
        const std::string* value = Get(section, key);
        if (!value || value->empty())
            return fallback;
        return std::atoi(value->c_str());
    }

    double Double(std::string_view section, std::string_view key, double fallback = 0.0) const
    {
        const std::string* value = Get(section, key);
        if (!value || value->empty())
            return fallback;
        return std::atof(value->c_str());
    }

    // CCINIClass::ReadBool: first character decides, anything else is `fallback`.
    bool Bool(std::string_view section, std::string_view key, bool fallback = false) const
    {
        const std::string* value = Get(section, key);
        if (!value || value->empty())
            return fallback;
        switch (std::toupper(static_cast<unsigned char>((*value)[0])))
        {
        case '0': case 'F': case 'N': return false;
        case '1': case 'T': case 'Y': return true;
        default: return fallback;
        }
    }

    const std::vector<std::string>& SectionNames() const { return sectionNames_; }

    // Entries of one section in file order.
    const std::vector<std::pair<std::string, std::string>>* Entries(std::string_view section) const
    {
        const int index = FindSection(section);
        if (index < 0)
            return nullptr;
        return &sections_[static_cast<size_t>(index)].values;
    }

    static std::string Upper(std::string_view text)
    {
        std::string out(text);
        for (char& c : out)
            c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        return out;
    }

private:
    struct Section
    {
        std::string name;
        std::vector<std::pair<std::string, std::string>> values;
        std::unordered_map<std::string, std::string> map;
    };

    int FindSection(std::string_view name) const
    {
        const auto it = lookup_.find(Upper(name));
        return it == lookup_.end() ? -1 : static_cast<int>(it->second);
    }

    int SectionIndex(std::string_view name)
    {
        const auto it = lookup_.find(Upper(name));
        return it == lookup_.end() ? -1 : static_cast<int>(it->second);
    }

    std::vector<Section> sections_;
    std::vector<std::string> sectionNames_;
    std::unordered_map<std::string, size_t> lookup_;
};

}   // namespace mrender
