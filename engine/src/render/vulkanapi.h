#pragma once

// The only way the project's code reaches Vulkan: the headers of external/Vulkan-Headers with the dynamic dispatcher
// of vulkan.hpp, the same configuration nvrhi's Vulkan back end is built with. No function of the Vulkan loader is
// linked; every call goes through the dispatcher's function pointers (VULKAN_HPP_DEFAULT_DISPATCHER.vkXxx), which the
// device manager fills after opening libvulkan.so.1. The C functions are used rather than the vk:: wrappers, because
// those report errors by exceptions.
#ifndef VK_NO_PROTOTYPES
    #define VK_NO_PROTOTYPES
#endif
#define VULKAN_HPP_DISPATCH_LOADER_DYNAMIC 1
#include <vulkan/vulkan.hpp>
