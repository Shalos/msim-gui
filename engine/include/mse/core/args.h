#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace mse
{
    // Command line parser for the project's programs. Options are written "--name" (flag), "--name value" or
    // "--name=value"; "--" ends the options; everything else is a positional argument. The targets passed to the Add
    // functions must outlive the parser; they keep their value unless the option is given.
    class ArgParser
    {
        public:
        ArgParser(std::string program, std::string description);

        // name without the leading "--".
        void AddFlag(std::string name, std::string help, bool& target);
        void AddString(std::string name, std::string valueName, std::string help, std::string& target);
        // Accepts decimal digits only, up to 4294967295.
        void AddUint(std::string name, std::string valueName, std::string help, uint32_t& target);

        // arguments: the command line without the program name. Returns false and sets the error text on an unknown
        // option, a missing or malformed value, or a value given to a flag.
        bool Parse(const std::vector<std::string>& arguments);
        // Convenience for main: skips argv[0].
        bool Parse(int argc, char** argv);

        const std::string& GetError() const;
        const std::vector<std::string>& GetPositional() const;
        // Usage text listing all options.
        std::string GetHelp() const;

        private:
        enum class OptionType : uint8_t
        {
            FLAG,
            STRING,
            UINT
        };

        struct Option
        {
            OptionType Type = OptionType::FLAG;
            std::string Name;
            std::string ValueName;
            std::string Help;
            bool* FlagTarget = nullptr;
            std::string* StringTarget = nullptr;
            uint32_t* UintTarget = nullptr;
        };

        const Option* FindOption(const std::string& name) const;
        bool AssignValue(const Option& option, const std::string& value);

        std::string mProgram;
        std::string mDescription;
        std::vector<Option> mOptions;
        std::vector<std::string> mPositional;
        std::string mError;
    };
}
