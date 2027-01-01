// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "common/params.hpp"

#include <format>
#include <stdexcept>

#include <yaml-cpp/yaml.h>


namespace lance
{

std::string Param::toText() const
{
    if (const auto* number = std::get_if<double*>(&this->value))
    {
        return std::format("{:g}", **number);
    }
    if (const auto* whole = std::get_if<int*>(&this->value))
    {
        return std::to_string(**whole);
    }
    if (const auto* flag = std::get_if<bool*>(&this->value))
    {
        return **flag ? "true" : "false";
    }

    return **std::get_if<std::string*>(&this->value);
}

void ParamSet::add(
    const std::string& name,
    double& value,
    double lowest,
    double highest,
    const std::string& help)
{
    this->params.push_back(
        {this->prefix + name, &value, lowest, highest, help});
}

void ParamSet::add(
    const std::string& name,
    int& value,
    int lowest,
    int highest,
    const std::string& help)
{
    this->params.push_back(
        {this->prefix + name,
         &value,
         static_cast<double>(lowest),
         static_cast<double>(highest),
         help});
}

void ParamSet::add(
    const std::string& name,
    bool& value,
    const std::string& help)
{
    this->params.push_back({this->prefix + name, &value, 0., 0., help});
}

void ParamSet::add(
    const std::string& name,
    std::string& value,
    const std::string& help)
{
    this->params.push_back({this->prefix + name, &value, 0., 0., help});
}

std::string ParamSet::set(const std::string& name, const std::string& text)
{
    for (Param& param : this->params)
    {
        if (param.name != name)
        {
            continue;
        }
        try
        {
            if (auto* flag = std::get_if<bool*>(&param.value))
            {
                if (text != "true" && text != "false")
                {
                    return std::format(
                        "{}: '{}' isn't true or false",
                        name,
                        text);
                }

                **flag = (text == "true");
                return "";
            }
            if (auto* word = std::get_if<std::string*>(&param.value))
            {
                **word = text;
                return "";
            }

            size_t used = 0;
            const double number = std::stod(text, &used);

            if (used != text.size())
            {
                return std::format("{}: '{}' isn't a number", name, text);
            }
            if (number < param.lowest || number > param.highest)
            {
                return std::format(
                    "{}: {:g} is outside {:g} to {:g}",
                    name,
                    number,
                    param.lowest,
                    param.highest);
            }
            if (auto* whole = std::get_if<int*>(&param.value))
            {
                **whole = static_cast<int>(number);
            }
            else
            {
                **std::get_if<double*>(&param.value) = number;
            }

            return "";
        }
        catch (const std::logic_error&)  // stod: no number, or too large
        {
            return std::format("{}: '{}' isn't a number", name, text);
        }
    }

    return std::format("{}: there is no such parameter", name);
}

std::vector<std::string> loadParams(
    const std::string& file,
    const std::string& node,
    ParamSet& params)
{
    std::vector<std::string> problems;
    const YAML::Node values = YAML::LoadFile(file)[node]["ros__parameters"];
    for (const auto& entry : values)
    {
        const std::string name = entry.first.as<std::string>();
        const std::string problem =
            params.set(name, entry.second.as<std::string>());
        if (!problem.empty())
        {
            problems.push_back(problem);
        }
    }

    return problems;
}

}  // namespace lance
