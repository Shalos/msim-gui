#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "mse/editor/editorapp.h"

// msim-editor. Everything is in mse_editorlib (mse::editor::editorMain), so tests can run the same code.
int main(int argc, char** argv)
{
    std::vector<std::string> arguments;
    for(int32_t i = 1; i < argc; ++i)
    {
        arguments.emplace_back(argv[i]);
    }
    // The project's code throws no exceptions; this catches what the standard library or third-party code may throw
    // (out of memory, for example), so the program ends with a message and a failure status instead of aborting.
    try
    {
        return mse::editor::editorMain(arguments);
    }
    catch(const std::exception& exception)
    {
        std::cerr << "msim-editor: unexpected error: " << exception.what() << std::endl;
    }
    catch(...)
    {
        std::cerr << "msim-editor: unexpected error" << std::endl;
    }
    return 1;
}
