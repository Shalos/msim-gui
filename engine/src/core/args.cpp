#include "args.h"

#include <algorithm>
#include <format>
#include <utility>

namespace mse
{
    ArgParser::ArgParser(std::string program, std::string description) : mProgram(std::move(program)), mDescription(std::move(description))
    {
    }

    void ArgParser::AddFlag(std::string name, std::string help, bool& target)
    {
        Option option;
        option.Type = OptionType::FLAG;
        option.Name = std::move(name);
        option.Help = std::move(help);
        option.FlagTarget = &target;
        mOptions.push_back(std::move(option));
    }

    void ArgParser::AddString(std::string name, std::string valueName, std::string help, std::string& target)
    {
        Option option;
        option.Type = OptionType::STRING;
        option.Name = std::move(name);
        option.ValueName = std::move(valueName);
        option.Help = std::move(help);
        option.StringTarget = &target;
        mOptions.push_back(std::move(option));
    }

    void ArgParser::AddUint(std::string name, std::string valueName, std::string help, uint32_t& target)
    {
        Option option;
        option.Type = OptionType::UINT;
        option.Name = std::move(name);
        option.ValueName = std::move(valueName);
        option.Help = std::move(help);
        option.UintTarget = &target;
        mOptions.push_back(std::move(option));
    }

    bool ArgParser::Parse(const std::vector<std::string>& arguments)
    {
        mError.clear();
        mPositional.clear();
        bool optionsEnded = false;
        for(uint32_t i = 0; i < arguments.size(); ++i)
        {
            const std::string& argument = arguments[i];
            if(optionsEnded || !argument.starts_with("--"))
            {
                mPositional.push_back(argument);
                continue;
            }
            if(argument == "--")
            {
                optionsEnded = true;
                continue;
            }

            const uint64_t equalPosition = argument.find('=');
            const bool hasInlineValue = equalPosition != std::string::npos;
            const std::string name = argument.substr(2, hasInlineValue ? equalPosition - 2 : std::string::npos);
            const Option* option = FindOption(name);
            if(option == nullptr)
            {
                mError = std::format("unknown option '--{}'", name);
                return false;
            }

            if(option->Type == OptionType::FLAG)
            {
                if(hasInlineValue)
                {
                    mError = std::format("option '--{}' does not take a value", name);
                    return false;
                }
                *option->FlagTarget = true;
                continue;
            }

            std::string value;
            if(hasInlineValue)
            {
                value = argument.substr(equalPosition + 1);
            }
            else if(i + 1 < arguments.size())
            {
                value = arguments[++i];
            }
            else
            {
                mError = std::format("option '--{}' needs a value", name);
                return false;
            }
            if(!AssignValue(*option, value))
            {
                return false;
            }
        }
        return true;
    }

    bool ArgParser::Parse(int argc, char** argv)
    {
        std::vector<std::string> arguments;
        for(int32_t i = 1; i < argc; ++i)
        {
            arguments.emplace_back(argv[i]);
        }
        return Parse(arguments);
    }

    const std::string& ArgParser::GetError() const
    {
        return mError;
    }

    const std::vector<std::string>& ArgParser::GetPositional() const
    {
        return mPositional;
    }

    std::string ArgParser::GetHelp() const
    {
        std::string help = std::format("{}\n\nUsage: {} [options]\n\nOptions:\n", mDescription, mProgram);
        uint32_t width = 0;
        std::vector<std::string> labels;
        for(const Option& option : mOptions)
        {
            std::string label = "--" + option.Name;
            if(option.Type != OptionType::FLAG)
            {
                label += " <" + option.ValueName + ">";
            }
            width = std::max(width, static_cast<uint32_t>(label.size()));
            labels.push_back(std::move(label));
        }
        for(uint32_t i = 0; i < mOptions.size(); ++i)
        {
            help += std::format("  {:<{}}  {}\n", labels[i], width, mOptions[i].Help);
        }
        return help;
    }

    const ArgParser::Option* ArgParser::FindOption(const std::string& name) const
    {
        for(const Option& option : mOptions)
        {
            if(option.Name == name)
            {
                return &option;
            }
        }
        return nullptr;
    }

    bool ArgParser::AssignValue(const Option& option, const std::string& value)
    {
        if(option.Type == OptionType::STRING)
        {
            *option.StringTarget = value;
            return true;
        }

        // Decimal digits only: no sign, no spaces, no overflow past 32 bits.
        uint64_t number = 0;
        bool valid = !value.empty() && value.size() <= 10;
        for(uint32_t i = 0; valid && i < value.size(); ++i)
        {
            if(value[i] < '0' || value[i] > '9')
            {
                valid = false;
                break;
            }
            number = number * 10 + static_cast<uint64_t>(value[i] - '0');
        }
        if(!valid || number > 0xffffffffull)
        {
            mError = std::format("option '--{}' needs a whole number from 0 to 4294967295, got '{}'", option.Name, value);
            return false;
        }
        *option.UintTarget = static_cast<uint32_t>(number);
        return true;
    }
}
