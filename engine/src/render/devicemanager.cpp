#include "devicemanager.h"

#ifdef _WIN32
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #ifndef NOGDI
        #define NOGDI
    #endif
    #include <windows.h>
    #undef ERROR
    #undef DELETE
#else
    #include <dlfcn.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <deque>

#include "vulkanapi.h"

#include <nvrhi/validation.h>
#include <nvrhi/vulkan.h>

#include "mse/core/log.h"

// The storage of vulkan.hpp's default dispatcher. nvrhi's Vulkan back end (a static library) declares it and expects
// the program to define it in exactly one translation unit: this one.
VULKAN_HPP_DEFAULT_DISPATCH_LOADER_DYNAMIC_STORAGE

#ifndef MSE_ENABLE_VALIDATION_DEFAULT
    #define MSE_ENABLE_VALIDATION_DEFAULT 0
#endif

namespace mse
{
    namespace
    {
        const char* const ValidationLayerName = "VK_LAYER_KHRONOS_validation";
        // Frames submitted but not finished by the device before the next frame waits for the oldest one. Without the
        // limit a program that produces frames faster than the device finishes them (easy with a CPU rasterizer and
        // no display to wait for) queues work without bound: every unfinished frame holds its command buffer, its
        // upload memory and the resources it uses.
        constexpr uint32_t MaxFramesInFlight = 2;

        uint32_t ManagerCount = 0;

        auto& api()
        {
            return VULKAN_HPP_DEFAULT_DISPATCHER;
        }

        const char* resultName(VkResult result)
        {
            return nvrhi::vulkan::resultToString(result);
        }

        std::string toLower(std::string text)
        {
            for(char& c : text)
            {
                c = static_cast<char>(std::tolower(static_cast<uint8_t>(c)));
            }
            return text;
        }

        // MSE_VK_DEVICE=type:<type> chooses by device type (docs/testing.md, "Devices").
        constexpr const char* DeviceTypePrefix = "type:";

        bool isNumber(const std::string& text)
        {
            return !text.empty() && std::all_of(text.begin(), text.end(), [](char c)
                                                {
                                                    return c >= '0' && c <= '9';
                                                });
        }

        const char* deviceTypeName(VkPhysicalDeviceType type)
        {
            switch(type)
            {
            case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
                return "discrete";
            case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
                return "integrated";
            case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
                return "virtual";
            case VK_PHYSICAL_DEVICE_TYPE_CPU:
                return "CPU";
            default:
                return "other";
            }
        }

        // Preference of a device type: discrete > integrated > virtual > CPU > anything else.
        uint32_t deviceTypeRank(VkPhysicalDeviceType type)
        {
            switch(type)
            {
            case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
                return 4;
            case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
                return 3;
            case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU:
                return 2;
            case VK_PHYSICAL_DEVICE_TYPE_CPU:
                return 1;
            default:
                return 0;
            }
        }

        struct Candidate
        {
            VkPhysicalDevice Device = VK_NULL_HANDLE;
            std::string Name;
            VkPhysicalDeviceType Type = VK_PHYSICAL_DEVICE_TYPE_OTHER;
            // Empty if the device can be used; otherwise why not.
            std::string Unusable;
            uint32_t GraphicsQueueFamily = 0;
        };

        std::vector<const char*> toPointers(const std::vector<std::string>& names)
        {
            std::vector<const char*> pointers;
            pointers.reserve(names.size());
            for(const std::string& name : names)
            {
                pointers.push_back(name.c_str());
            }
            return pointers;
        }

        bool contains(const std::vector<std::string>& names, const std::string& name)
        {
            return std::find(names.begin(), names.end(), name) != names.end();
        }
    }

    bool resolveValidationRequest(bool requested)
    {
        const char* variable = std::getenv("MSE_VK_VALIDATION");
        if(variable != nullptr && variable[0] != '\0')
        {
            return std::strcmp(variable, "0") != 0;
        }
        return requested || MSE_ENABLE_VALIDATION_DEFAULT != 0;
    }

    bool isValidationRequired()
    {
        const char* variable = std::getenv("MSE_REQUIRE_VALIDATION");
        return variable != nullptr && std::strcmp(variable, "1") == 0;
    }

    struct DeviceManager::Impl
    {
        // Receives nvrhi's own messages (its validation wrapper and its Vulkan back end).
        class MessageCallback : public nvrhi::IMessageCallback
        {
            public:
            explicit MessageCallback(Impl& impl)
                : mImpl(impl)
            {
            }

            void message(nvrhi::MessageSeverity severity, const char* messageText) override
            {
                const char* text = messageText != nullptr ? messageText : "";
                if(severity == nvrhi::MessageSeverity::Error || severity == nvrhi::MessageSeverity::Fatal)
                {
                    ++mImpl.ErrorCount;
                    logError("nvrhi", "{}", text);
                }
                else if(severity == nvrhi::MessageSeverity::Warning)
                {
                    ++mImpl.WarningCount;
                    logWarn("nvrhi", "{}", text);
                }
                else
                {
                    logDebug("nvrhi", "{}", text);
                }
            }

            private:
            Impl& mImpl;
        };

        struct SwapchainImage
        {
            nvrhi::TextureHandle Texture;
            nvrhi::FramebufferHandle Framebuffer;
        };

        Impl()
            : Callback(*this)
        {
        }

        static VKAPI_ATTR VkBool32 VKAPI_CALL onDebugMessage(VkDebugUtilsMessageSeverityFlagBitsEXT severity, VkDebugUtilsMessageTypeFlagsEXT types, const VkDebugUtilsMessengerCallbackDataEXT* data, void* userData)
        {
            Impl* impl = static_cast<Impl*>(userData);
            if(impl == nullptr || (types & VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT) == 0)
            {
                return VK_FALSE;
            }
            const char* text = data != nullptr && data->pMessage != nullptr ? data->pMessage : "";
            if((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) != 0)
            {
                ++impl->ErrorCount;
                logError("vulkan", "validation error: {}", text);
            }
            else if((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) != 0)
            {
                ++impl->WarningCount;
                logWarn("vulkan", "validation warning: {}", text);
            }
            return VK_FALSE;
        }

        VkDebugUtilsMessengerCreateInfoEXT MakeMessengerInfo()
        {
            VkDebugUtilsMessengerCreateInfoEXT info = {};
            info.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
            info.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
            info.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT;
            info.pfnUserCallback = &Impl::onDebugMessage;
            info.pUserData = this;
            return info;
        }

        bool LoadVulkan();
        bool CreateInstance();
        bool ChoosePhysicalDevice();
        bool CreateDevice();
        bool CreateSwapchainObjects(uint32_t width, uint32_t height);
        void LimitFramesInFlight();
        void ReleaseSwapchainImages();
        void DestroySwapchain();
        void Destroy();

        DeviceDesc Desc;
        std::atomic<uint64_t> WarningCount = 0;
        std::atomic<uint64_t> ErrorCount = 0;
        MessageCallback Callback;
        ValidationState Validation = ValidationState::NOT_REQUESTED;
        bool HasDebugUtils = false;
        std::vector<std::string> InstanceExtensions;
        std::vector<std::string> DeviceExtensions;

        void* Library = nullptr;
        VkInstance Instance = VK_NULL_HANDLE;
        VkDebugUtilsMessengerEXT Messenger = VK_NULL_HANDLE;
        VkPhysicalDevice PhysicalDevice = VK_NULL_HANDLE;
        VkDevice Device = VK_NULL_HANDLE;
        VkQueue GraphicsQueue = VK_NULL_HANDLE;
        uint32_t GraphicsQueueFamily = 0;
        std::string DeviceName;
        // deviceTypeName of the chosen device: "discrete", "integrated", "virtual", "CPU" or "other".
        std::string DeviceType;

        nvrhi::vulkan::DeviceHandle VulkanDevice;
        // VulkanDevice, or the validation wrapper around it.
        nvrhi::DeviceHandle NvrhiDevice;

        VkSurfaceKHR Surface = VK_NULL_HANDLE;
        VkSwapchainKHR Swapchain = VK_NULL_HANDLE;
        uint32_t SwapchainWidth = 0;
        uint32_t SwapchainHeight = 0;
        bool VSync = true;
        VkPresentModeKHR PresentMode = VK_PRESENT_MODE_FIFO_KHR;
        uint32_t SwapchainCreations = 0;
        // framebufferColorSampleCounts & framebufferDepthSampleCounts of the chosen device.
        uint32_t SampleCounts = 1;
        // Set when presenting reported that the swapchain no longer matches the surface.
        bool SwapchainOutdated = false;
        bool FrameAcquired = false;
        std::vector<SwapchainImage> Images;
        uint32_t ImageIndex = 0;
        // One semaphore per swapchain image for presenting, and a ring of the same length for acquiring.
        std::vector<VkSemaphore> PresentSemaphores;
        std::vector<VkSemaphore> AcquireSemaphores;
        uint32_t AcquireIndex = 0;
        // One event query per frame that the device has not finished (at most MaxFramesInFlight), and the queries
        // waiting for reuse (at most as many).
        std::deque<nvrhi::EventQueryHandle> FramesInFlight;
        std::vector<nvrhi::EventQueryHandle> QueryPool;
    };

    bool DeviceManager::Impl::LoadVulkan()
    {
        // Never closed again: drivers register exit handlers, and unloading the loader under them is not safe.
#ifdef _WIN32
        HMODULE module = LoadLibraryA("vulkan-1.dll");
        if(module == nullptr)
        {
            logError("vulkan", "cannot open the Vulkan loader vulkan-1.dll: is a Vulkan driver installed?");
            return false;
        }
        const FARPROC symbol = GetProcAddress(module, "vkGetInstanceProcAddr");
        if(symbol == nullptr)
        {
            FreeLibrary(module);
            logError("vulkan", "the Vulkan loader has no vkGetInstanceProcAddr");
            return false;
        }
        Library = static_cast<void*>(module);
        const PFN_vkGetInstanceProcAddr getInstanceProcAddr = reinterpret_cast<PFN_vkGetInstanceProcAddr>(symbol);  // GetProcAddress function pointer
#else
        Library = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
        if(Library == nullptr)
        {
            Library = dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
        }
        if(Library == nullptr)
        {
            logError("vulkan", "cannot open the Vulkan loader libvulkan.so.1: is a Vulkan driver installed?");
            return false;
        }
        const PFN_vkGetInstanceProcAddr getInstanceProcAddr = reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(Library, "vkGetInstanceProcAddr"));  // dlsym's function pointer
        if(getInstanceProcAddr == nullptr)
        {
            logError("vulkan", "the Vulkan loader has no vkGetInstanceProcAddr");
            return false;
        }
#endif
        api().init(getInstanceProcAddr);
        return true;
    }

    bool DeviceManager::Impl::CreateInstance()
    {
        uint32_t loaderVersion = VK_API_VERSION_1_0;
        if(api().vkEnumerateInstanceVersion != nullptr)
        {
            api().vkEnumerateInstanceVersion(&loaderVersion);
        }
        if(loaderVersion < VK_API_VERSION_1_3)
        {
            logError("vulkan", "the Vulkan loader supports version {}.{}, but 1.3 is needed", VK_API_VERSION_MAJOR(loaderVersion), VK_API_VERSION_MINOR(loaderVersion));
            return false;
        }

        uint32_t count = 0;
        api().vkEnumerateInstanceExtensionProperties(nullptr, &count, nullptr);
        std::vector<VkExtensionProperties> extensions(count);
        api().vkEnumerateInstanceExtensionProperties(nullptr, &count, extensions.data());
        std::vector<std::string> available;
        for(uint32_t i = 0; i < count && i < extensions.size(); ++i)
        {
            available.emplace_back(extensions[i].extensionName);
        }

        count = 0;
        api().vkEnumerateInstanceLayerProperties(&count, nullptr);
        std::vector<VkLayerProperties> layers(count);
        api().vkEnumerateInstanceLayerProperties(&count, layers.data());
        bool hasValidationLayer = false;
        for(uint32_t i = 0; i < count && i < layers.size(); ++i)
        {
            hasValidationLayer = hasValidationLayer || std::strcmp(layers[i].layerName, ValidationLayerName) == 0;
        }

        InstanceExtensions.clear();
        for(const std::string& extension : Desc.InstanceExtensions)
        {
            if(!contains(available, extension))
            {
                logError("vulkan", "the instance extension {} is not available", extension);
                return false;
            }
            if(!contains(InstanceExtensions, extension))
            {
                InstanceExtensions.push_back(extension);
            }
        }

        std::vector<const char*> layerNames;
        if(Desc.EnableValidation)
        {
            if(hasValidationLayer)
            {
                Validation = ValidationState::ENABLED;
                layerNames.push_back(ValidationLayerName);
            }
            else
            {
                Validation = ValidationState::UNAVAILABLE;
                if(isValidationRequired())
                {
                    logError("vulkan", "validation is required (MSE_REQUIRE_VALIDATION=1), but the layer {} is not installed", ValidationLayerName);
                    return false;
                }
                logInfo("vulkan", "validation was requested, but the layer {} is not installed: running without it", ValidationLayerName);
            }
            HasDebugUtils = contains(available, VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
            if(HasDebugUtils && !contains(InstanceExtensions, VK_EXT_DEBUG_UTILS_EXTENSION_NAME))
            {
                InstanceExtensions.emplace_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
            }
        }

        VkApplicationInfo applicationInfo = {};
        applicationInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
        applicationInfo.pApplicationName = Desc.ApplicationName.c_str();
        applicationInfo.pEngineName = "mse";
        applicationInfo.apiVersion = VK_API_VERSION_1_3;

        const std::vector<const char*> extensionNames = toPointers(InstanceExtensions);
        // The messenger in pNext also reports problems of instance creation and destruction.
        VkDebugUtilsMessengerCreateInfoEXT messengerInfo = MakeMessengerInfo();
        VkInstanceCreateInfo instanceInfo = {};
        instanceInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
        instanceInfo.pNext = HasDebugUtils ? &messengerInfo : nullptr;
        instanceInfo.pApplicationInfo = &applicationInfo;
        instanceInfo.enabledLayerCount = static_cast<uint32_t>(layerNames.size());
        instanceInfo.ppEnabledLayerNames = layerNames.data();
        instanceInfo.enabledExtensionCount = static_cast<uint32_t>(extensionNames.size());
        instanceInfo.ppEnabledExtensionNames = extensionNames.data();
        const VkResult result = api().vkCreateInstance(&instanceInfo, nullptr, &Instance);
        if(result != VK_SUCCESS)
        {
            logError("vulkan", "cannot create the Vulkan instance: {}", resultName(result));
            Instance = VK_NULL_HANDLE;
            return false;
        }
        api().init(vk::Instance(Instance));

        if(HasDebugUtils)
        {
            const VkResult messengerResult = api().vkCreateDebugUtilsMessengerEXT(Instance, &messengerInfo, nullptr, &Messenger);
            if(messengerResult != VK_SUCCESS)
            {
                logError("vulkan", "cannot create the debug messenger: {}", resultName(messengerResult));
                Messenger = VK_NULL_HANDLE;
                return false;
            }
        }
        return true;
    }

    bool DeviceManager::Impl::ChoosePhysicalDevice()
    {
        uint32_t count = 0;
        api().vkEnumeratePhysicalDevices(Instance, &count, nullptr);
        std::vector<VkPhysicalDevice> devices(count);
        api().vkEnumeratePhysicalDevices(Instance, &count, devices.data());
        devices.resize(std::min<uint64_t>(count, devices.size()));
        if(devices.empty())
        {
            logError("vulkan", "no Vulkan device found");
            return false;
        }

        std::vector<Candidate> candidates;
        for(VkPhysicalDevice device : devices)
        {
            Candidate candidate;
            candidate.Device = device;
            VkPhysicalDeviceProperties properties = {};
            api().vkGetPhysicalDeviceProperties(device, &properties);
            candidate.Name = properties.deviceName;
            candidate.Type = properties.deviceType;

            if(properties.apiVersion < VK_API_VERSION_1_3)
            {
                candidate.Unusable = "no Vulkan 1.3";
            }
            else
            {
                VkPhysicalDeviceVulkan13Features features13 = {};
                features13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
                VkPhysicalDeviceVulkan12Features features12 = {};
                features12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
                features12.pNext = &features13;
                VkPhysicalDeviceFeatures2 features = {};
                features.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
                features.pNext = &features12;
                api().vkGetPhysicalDeviceFeatures2(device, &features);
                if(features13.dynamicRendering != VK_TRUE || features13.synchronization2 != VK_TRUE || features13.shaderDemoteToHelperInvocation != VK_TRUE || features12.timelineSemaphore != VK_TRUE)
                {
                    candidate.Unusable = "no dynamic rendering, synchronization2, demotion to helper invocations or timeline semaphores";
                }
            }

            uint32_t familyCount = 0;
            api().vkGetPhysicalDeviceQueueFamilyProperties(device, &familyCount, nullptr);
            std::vector<VkQueueFamilyProperties> families(familyCount);
            api().vkGetPhysicalDeviceQueueFamilyProperties(device, &familyCount, families.data());
            bool hasGraphicsQueue = false;
            for(uint32_t i = 0; i < familyCount && i < families.size() && !hasGraphicsQueue; ++i)
            {
                if(families[i].queueCount > 0 && (families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0)
                {
                    hasGraphicsQueue = true;
                    candidate.GraphicsQueueFamily = i;
                }
            }
            if(!hasGraphicsQueue && candidate.Unusable.empty())
            {
                candidate.Unusable = "no graphics queue";
            }

            if(Desc.EnableSwapchain && candidate.Unusable.empty())
            {
                uint32_t extensionCount = 0;
                api().vkEnumerateDeviceExtensionProperties(device, nullptr, &extensionCount, nullptr);
                std::vector<VkExtensionProperties> extensions(extensionCount);
                api().vkEnumerateDeviceExtensionProperties(device, nullptr, &extensionCount, extensions.data());
                bool hasSwapchain = false;
                for(uint32_t i = 0; i < extensionCount && i < extensions.size(); ++i)
                {
                    hasSwapchain = hasSwapchain || std::strcmp(extensions[i].extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0;
                }
                if(!hasSwapchain)
                {
                    candidate.Unusable = "no swapchain extension";
                }
            }
            candidates.push_back(std::move(candidate));
        }

        for(uint32_t i = 0; i < candidates.size(); ++i)
        {
            const Candidate& candidate = candidates[i];
            logDebug("vulkan", "device {}: {} ({}){}{}", i, candidate.Name, deviceTypeName(candidate.Type), candidate.Unusable.empty() ? "" : ", unusable: ", candidate.Unusable);
        }

        const Candidate* chosen = nullptr;
        const char* variable = std::getenv("MSE_VK_DEVICE");
        if(variable != nullptr && variable[0] != '\0')
        {
            // An explicit choice is never replaced by another device: a wrong name fails.
            const std::string wanted = variable;
            const std::string wantedLower = toLower(wanted);
            if(wantedLower.rfind(DeviceTypePrefix, 0) == 0)
            {
                // "type:<type>": the first usable device of that type (as deviceTypeName names it, in any case)
                const std::string type = wantedLower.substr(std::strlen(DeviceTypePrefix));
                const VkPhysicalDeviceType types[] = {VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU, VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU, VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU, VK_PHYSICAL_DEVICE_TYPE_CPU, VK_PHYSICAL_DEVICE_TYPE_OTHER};
                bool known = false;
                for(VkPhysicalDeviceType candidateType : types)
                {
                    known = known || toLower(deviceTypeName(candidateType)) == type;
                }
                if(!known)
                {
                    logError("vulkan", "MSE_VK_DEVICE={} names no device type: the types are discrete, integrated, virtual, cpu and other", wanted);
                    return false;
                }
                for(const Candidate& candidate : candidates)
                {
                    if(toLower(deviceTypeName(candidate.Type)) == type && (chosen == nullptr || (!chosen->Unusable.empty() && candidate.Unusable.empty())))
                    {
                        chosen = &candidate;
                    }
                }
            }
            else if(isNumber(wanted))
            {
                const uint64_t index = std::strtoull(wanted.c_str(), nullptr, 10);
                if(index < candidates.size())
                {
                    chosen = &candidates[index];
                }
            }
            else
            {
                for(const Candidate& candidate : candidates)
                {
                    if(chosen == nullptr && toLower(candidate.Name).find(wantedLower) != std::string::npos)
                    {
                        chosen = &candidate;
                    }
                }
            }
            if(chosen == nullptr)
            {
                logError("vulkan", "MSE_VK_DEVICE={} names none of the {} Vulkan devices", wanted, candidates.size());
                return false;
            }
            if(!chosen->Unusable.empty())
            {
                logError("vulkan", "MSE_VK_DEVICE={} selects {}, which cannot be used: {}", wanted, chosen->Name, chosen->Unusable);
                return false;
            }
        }
        else
        {
            for(const Candidate& candidate : candidates)
            {
                if(candidate.Unusable.empty() && (chosen == nullptr || deviceTypeRank(candidate.Type) > deviceTypeRank(chosen->Type)))
                {
                    chosen = &candidate;
                }
            }
            if(chosen == nullptr)
            {
                for(const Candidate& candidate : candidates)
                {
                    logError("vulkan", "device {} cannot be used: {}", candidate.Name, candidate.Unusable);
                }
                return false;
            }
        }

        PhysicalDevice = chosen->Device;
        GraphicsQueueFamily = chosen->GraphicsQueueFamily;
        VkPhysicalDeviceProperties properties = {};
        api().vkGetPhysicalDeviceProperties(PhysicalDevice, &properties);
        SampleCounts = static_cast<uint32_t>(properties.limits.framebufferColorSampleCounts & properties.limits.framebufferDepthSampleCounts) | 1u;
        DeviceName = chosen->Name;
        DeviceType = deviceTypeName(chosen->Type);
        return true;
    }

    bool DeviceManager::Impl::CreateDevice()
    {
        // Every feature of Vulkan 1.0 the device has, except robust buffer access (it costs performance and hides
        // out-of-bounds accesses); of the later versions only what nvrhi needs. Later needs are added here.
        VkPhysicalDeviceFeatures supported = {};
        api().vkGetPhysicalDeviceFeatures(PhysicalDevice, &supported);
        supported.robustBufferAccess = VK_FALSE;

        VkPhysicalDeviceVulkan13Features features13 = {};
        features13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        features13.dynamicRendering = VK_TRUE;
        features13.synchronization2 = VK_TRUE;
        // "discard" in a fragment shader compiled for Vulkan 1.3 is OpDemoteToHelperInvocation (the scene shaders
        // cut masked materials with it). Every Vulkan 1.3 device has the feature; it still has to be enabled.
        features13.shaderDemoteToHelperInvocation = VK_TRUE;
        VkPhysicalDeviceVulkan12Features features12 = {};
        features12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
        features12.pNext = &features13;
        features12.timelineSemaphore = VK_TRUE;

        DeviceExtensions.clear();
        if(Desc.EnableSwapchain)
        {
            DeviceExtensions.emplace_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
        }
        const std::vector<const char*> extensionNames = toPointers(DeviceExtensions);

        const float priority = 1.0f;
        VkDeviceQueueCreateInfo queueInfo = {};
        queueInfo.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        queueInfo.queueFamilyIndex = GraphicsQueueFamily;
        queueInfo.queueCount = 1;
        queueInfo.pQueuePriorities = &priority;

        VkDeviceCreateInfo deviceInfo = {};
        deviceInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        deviceInfo.pNext = &features12;
        deviceInfo.queueCreateInfoCount = 1;
        deviceInfo.pQueueCreateInfos = &queueInfo;
        deviceInfo.enabledExtensionCount = static_cast<uint32_t>(extensionNames.size());
        deviceInfo.ppEnabledExtensionNames = extensionNames.data();
        deviceInfo.pEnabledFeatures = &supported;
        const VkResult result = api().vkCreateDevice(PhysicalDevice, &deviceInfo, nullptr, &Device);
        if(result != VK_SUCCESS)
        {
            logError("vulkan", "cannot create a device on {}: {}", DeviceName, resultName(result));
            Device = VK_NULL_HANDLE;
            return false;
        }
        api().init(vk::Device(Device));
        api().vkGetDeviceQueue(Device, GraphicsQueueFamily, 0, &GraphicsQueue);

        std::vector<const char*> instanceExtensionNames = toPointers(InstanceExtensions);
        std::vector<const char*> deviceExtensionNames = toPointers(DeviceExtensions);
        nvrhi::vulkan::DeviceDesc nvrhiDesc;
        nvrhiDesc.errorCB = &Callback;
        nvrhiDesc.instance = Instance;
        nvrhiDesc.physicalDevice = PhysicalDevice;
        nvrhiDesc.device = Device;
        nvrhiDesc.graphicsQueue = GraphicsQueue;
        nvrhiDesc.graphicsQueueIndex = static_cast<int>(GraphicsQueueFamily);
        nvrhiDesc.transferQueue = VK_NULL_HANDLE;
        nvrhiDesc.computeQueue = VK_NULL_HANDLE;
        nvrhiDesc.instanceExtensions = instanceExtensionNames.data();
        nvrhiDesc.numInstanceExtensions = instanceExtensionNames.size();
        nvrhiDesc.deviceExtensions = deviceExtensionNames.data();
        nvrhiDesc.numDeviceExtensions = deviceExtensionNames.size();
        VulkanDevice = nvrhi::vulkan::createDevice(nvrhiDesc);
        if(VulkanDevice == nullptr)
        {
            logError("vulkan", "cannot create the nvrhi device on {}", DeviceName);
            return false;
        }
        NvrhiDevice = VulkanDevice;
        if(Desc.EnableValidation)
        {
            NvrhiDevice = nvrhi::validation::createValidationLayer(VulkanDevice);
        }
        return NvrhiDevice != nullptr;
    }

    bool DeviceManager::Impl::CreateSwapchainObjects(uint32_t width, uint32_t height)
    {
        VkBool32 canPresent = VK_FALSE;
        api().vkGetPhysicalDeviceSurfaceSupportKHR(PhysicalDevice, GraphicsQueueFamily, Surface, &canPresent);
        if(canPresent != VK_TRUE)
        {
            logError("vulkan", "the graphics queue of {} cannot present to the window", DeviceName);
            return false;
        }

        VkSurfaceCapabilitiesKHR capabilities = {};
        VkResult result = api().vkGetPhysicalDeviceSurfaceCapabilitiesKHR(PhysicalDevice, Surface, &capabilities);
        if(result != VK_SUCCESS)
        {
            logError("vulkan", "cannot read the surface capabilities: {}", resultName(result));
            return false;
        }
        VkExtent2D extent = capabilities.currentExtent;
        if(extent.width == 0xffffffffu)
        {
            extent.width = std::clamp(width, capabilities.minImageExtent.width, capabilities.maxImageExtent.width);
            extent.height = std::clamp(height, capabilities.minImageExtent.height, capabilities.maxImageExtent.height);
        }
        if(extent.width == 0 || extent.height == 0)
        {
            // A minimized window: there is nothing to create, and nothing is wrong.
            return true;
        }

        uint32_t count = 0;
        api().vkGetPhysicalDeviceSurfaceFormatsKHR(PhysicalDevice, Surface, &count, nullptr);
        std::vector<VkSurfaceFormatKHR> formats(count);
        api().vkGetPhysicalDeviceSurfaceFormatsKHR(PhysicalDevice, Surface, &count, formats.data());
        VkFormat format = VK_FORMAT_UNDEFINED;
        nvrhi::Format nvrhiFormat = nvrhi::Format::UNKNOWN;
        for(uint32_t i = 0; i < count && i < formats.size(); ++i)
        {
            if(formats[i].colorSpace != VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)
            {
                continue;
            }
            if(formats[i].format == VK_FORMAT_B8G8R8A8_UNORM)
            {
                format = VK_FORMAT_B8G8R8A8_UNORM;
                nvrhiFormat = nvrhi::Format::BGRA8_UNORM;
            }
            else if(formats[i].format == VK_FORMAT_R8G8B8A8_UNORM && format == VK_FORMAT_UNDEFINED)
            {
                format = VK_FORMAT_R8G8B8A8_UNORM;
                nvrhiFormat = nvrhi::Format::RGBA8_UNORM;
            }
        }
        if(format == VK_FORMAT_UNDEFINED)
        {
            logError("vulkan", "the window surface offers neither BGRA8 nor RGBA8 (UNORM, sRGB color space)");
            return false;
        }

        count = 0;
        api().vkGetPhysicalDeviceSurfacePresentModesKHR(PhysicalDevice, Surface, &count, nullptr);
        std::vector<VkPresentModeKHR> presentModes(count);
        api().vkGetPhysicalDeviceSurfacePresentModesKHR(PhysicalDevice, Surface, &count, presentModes.data());
        VkPresentModeKHR presentMode = VK_PRESENT_MODE_FIFO_KHR;
        if(!VSync)
        {
            if(std::find(presentModes.begin(), presentModes.end(), VK_PRESENT_MODE_IMMEDIATE_KHR) != presentModes.end())
            {
                presentMode = VK_PRESENT_MODE_IMMEDIATE_KHR;
            }
            else if(std::find(presentModes.begin(), presentModes.end(), VK_PRESENT_MODE_MAILBOX_KHR) != presentModes.end())
            {
                presentMode = VK_PRESENT_MODE_MAILBOX_KHR;
            }
        }

        // The application clears the back buffer with a transfer and reads it back for screenshots.
        if((capabilities.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_DST_BIT) == 0)
        {
            logError("vulkan", "the window surface does not allow clearing its images");
            return false;
        }
        VkImageUsageFlags usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        if((capabilities.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) != 0)
        {
            usage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        }

        VkCompositeAlphaFlagBitsKHR compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
        if((capabilities.supportedCompositeAlpha & VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR) == 0)
        {
            compositeAlpha = VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR;
        }

        uint32_t imageCount = std::max<uint32_t>(capabilities.minImageCount + 1, 3);
        if(capabilities.maxImageCount != 0)
        {
            imageCount = std::min(imageCount, capabilities.maxImageCount);
        }

        VkSwapchainKHR oldSwapchain = Swapchain;
        VkSwapchainCreateInfoKHR swapchainInfo = {};
        swapchainInfo.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
        swapchainInfo.surface = Surface;
        swapchainInfo.minImageCount = imageCount;
        swapchainInfo.imageFormat = format;
        swapchainInfo.imageColorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
        swapchainInfo.imageExtent = extent;
        swapchainInfo.imageArrayLayers = 1;
        swapchainInfo.imageUsage = usage;
        swapchainInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
        swapchainInfo.preTransform = capabilities.currentTransform;
        swapchainInfo.compositeAlpha = compositeAlpha;
        swapchainInfo.presentMode = presentMode;
        swapchainInfo.clipped = VK_TRUE;
        swapchainInfo.oldSwapchain = oldSwapchain;
        VkSwapchainKHR swapchain = VK_NULL_HANDLE;
        result = api().vkCreateSwapchainKHR(Device, &swapchainInfo, nullptr, &swapchain);
        if(oldSwapchain != VK_NULL_HANDLE)
        {
            api().vkDestroySwapchainKHR(Device, oldSwapchain, nullptr);
            Swapchain = VK_NULL_HANDLE;
        }
        if(result != VK_SUCCESS)
        {
            logError("vulkan", "cannot create a {}x{} swapchain: {}", extent.width, extent.height, resultName(result));
            return false;
        }
        Swapchain = swapchain;
        SwapchainWidth = extent.width;
        SwapchainHeight = extent.height;
        SwapchainOutdated = false;
        PresentMode = presentMode;
        ++SwapchainCreations;

        count = 0;
        api().vkGetSwapchainImagesKHR(Device, Swapchain, &count, nullptr);
        std::vector<VkImage> images(count);
        api().vkGetSwapchainImagesKHR(Device, Swapchain, &count, images.data());
        for(uint32_t i = 0; i < count && i < images.size(); ++i)
        {
            nvrhi::TextureDesc textureDesc;
            textureDesc.width = extent.width;
            textureDesc.height = extent.height;
            textureDesc.format = nvrhiFormat;
            textureDesc.debugName = "swapchain image";
            textureDesc.initialState = nvrhi::ResourceStates::Present;
            textureDesc.keepInitialState = true;
            textureDesc.isRenderTarget = true;
            textureDesc.isShaderResource = false;

            SwapchainImage image;
            image.Texture = NvrhiDevice->createHandleForNativeTexture(nvrhi::ObjectTypes::VK_Image, nvrhi::Object(images[i]), textureDesc);
            if(image.Texture != nullptr)
            {
                image.Framebuffer = NvrhiDevice->createFramebuffer(nvrhi::FramebufferDesc().addColorAttachment(image.Texture));
            }
            if(image.Texture == nullptr || image.Framebuffer == nullptr)
            {
                logError("vulkan", "cannot wrap the swapchain images");
                return false;
            }
            Images.push_back(image);
        }

        VkSemaphoreCreateInfo semaphoreInfo = {};
        semaphoreInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        while(PresentSemaphores.size() < Images.size())
        {
            VkSemaphore presentSemaphore = VK_NULL_HANDLE;
            VkSemaphore acquireSemaphore = VK_NULL_HANDLE;
            if(api().vkCreateSemaphore(Device, &semaphoreInfo, nullptr, &presentSemaphore) != VK_SUCCESS || api().vkCreateSemaphore(Device, &semaphoreInfo, nullptr, &acquireSemaphore) != VK_SUCCESS)
            {
                logError("vulkan", "cannot create the swapchain semaphores");
                return false;
            }
            PresentSemaphores.push_back(presentSemaphore);
            AcquireSemaphores.push_back(acquireSemaphore);
        }
        return true;
    }

    void DeviceManager::Impl::LimitFramesInFlight()
    {
        while(FramesInFlight.size() >= MaxFramesInFlight)
        {
            nvrhi::EventQueryHandle oldest = FramesInFlight.front();
            FramesInFlight.pop_front();
            NvrhiDevice->waitEventQuery(oldest);
            QueryPool.push_back(oldest);
        }
        nvrhi::EventQueryHandle query;
        if(!QueryPool.empty())
        {
            query = QueryPool.back();
            QueryPool.pop_back();
        }
        else
        {
            query = NvrhiDevice->createEventQuery();
        }
        NvrhiDevice->resetEventQuery(query);
        NvrhiDevice->setEventQuery(query, nvrhi::CommandQueue::Graphics);
        FramesInFlight.push_back(query);

        NvrhiDevice->runGarbageCollection();
    }

    void DeviceManager::Impl::ReleaseSwapchainImages()
    {
        if(NvrhiDevice != nullptr)
        {
            NvrhiDevice->waitForIdle();
        }
        FramesInFlight.clear();
        Images.clear();
        FrameAcquired = false;
        if(NvrhiDevice != nullptr)
        {
            NvrhiDevice->runGarbageCollection();
        }
    }

    void DeviceManager::Impl::DestroySwapchain()
    {
        ReleaseSwapchainImages();
        QueryPool.clear();
        for(VkSemaphore semaphore : PresentSemaphores)
        {
            api().vkDestroySemaphore(Device, semaphore, nullptr);
        }
        for(VkSemaphore semaphore : AcquireSemaphores)
        {
            api().vkDestroySemaphore(Device, semaphore, nullptr);
        }
        PresentSemaphores.clear();
        AcquireSemaphores.clear();
        if(Swapchain != VK_NULL_HANDLE)
        {
            api().vkDestroySwapchainKHR(Device, Swapchain, nullptr);
            Swapchain = VK_NULL_HANDLE;
        }
        if(Surface != VK_NULL_HANDLE)
        {
            api().vkDestroySurfaceKHR(Instance, Surface, nullptr);
            Surface = VK_NULL_HANDLE;
        }
        SwapchainWidth = 0;
        SwapchainHeight = 0;
    }

    void DeviceManager::Impl::Destroy()
    {
        if(Device != VK_NULL_HANDLE)
        {
            DestroySwapchain();
        }
        if(NvrhiDevice != nullptr)
        {
            NvrhiDevice->waitForIdle();
            NvrhiDevice->runGarbageCollection();
        }
        NvrhiDevice = nullptr;
        VulkanDevice = nullptr;
        if(Device != VK_NULL_HANDLE)
        {
            api().vkDestroyDevice(Device, nullptr);
            Device = VK_NULL_HANDLE;
        }
        if(Messenger != VK_NULL_HANDLE)
        {
            api().vkDestroyDebugUtilsMessengerEXT(Instance, Messenger, nullptr);
            Messenger = VK_NULL_HANDLE;
        }
        if(Instance != VK_NULL_HANDLE)
        {
            api().vkDestroyInstance(Instance, nullptr);
            Instance = VK_NULL_HANDLE;
        }
    }

    DeviceManager::DeviceManager()
        : mImpl(std::make_unique<Impl>())
    {
        ++ManagerCount;
    }

    DeviceManager::~DeviceManager()
    {
        mImpl->Destroy();
        --ManagerCount;
    }

    std::unique_ptr<DeviceManager> DeviceManager::Create(const DeviceDesc& desc)
    {
        if(ManagerCount != 0)
        {
            logError("vulkan", "only one device manager can exist at a time");
            return nullptr;
        }
        std::unique_ptr<DeviceManager> manager(new DeviceManager());
        Impl& impl = *manager->mImpl;
        impl.Desc = desc;
        if(!impl.LoadVulkan() || !impl.CreateInstance() || !impl.ChoosePhysicalDevice() || !impl.CreateDevice())
        {
            return nullptr;
        }
        const char* validation = "off";
        if(impl.Validation == ValidationState::ENABLED)
        {
            validation = "on";
        }
        else if(impl.Validation == ValidationState::UNAVAILABLE)
        {
            validation = "requested, layer not installed";
        }
        logInfo("vulkan", "device {} (validation {})", impl.DeviceName, validation);
        return manager;
    }

    nvrhi::IDevice* DeviceManager::GetDevice() const
    {
        return mImpl->NvrhiDevice;
    }

    const std::string& DeviceManager::GetDeviceName() const
    {
        return mImpl->DeviceName;
    }

    const std::string& DeviceManager::GetDeviceType() const
    {
        return mImpl->DeviceType;
    }

    ValidationState DeviceManager::GetValidationState() const
    {
        return mImpl->Validation;
    }

    uint64_t DeviceManager::GetValidationWarningCount() const
    {
        return mImpl->WarningCount.load();
    }

    uint64_t DeviceManager::GetValidationErrorCount() const
    {
        return mImpl->ErrorCount.load();
    }

    uint64_t DeviceManager::GetValidationMessageCount() const
    {
        return mImpl->WarningCount.load() + mImpl->ErrorCount.load();
    }

    bool DeviceManager::SubmitDebugMessage(bool error, const std::string& text)
    {
        if(mImpl->Messenger == VK_NULL_HANDLE || api().vkSubmitDebugUtilsMessageEXT == nullptr)
        {
            return false;
        }
        VkDebugUtilsMessengerCallbackDataEXT data = {};
        data.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CALLBACK_DATA_EXT;
        data.pMessageIdName = "mse-submitted-message";
        data.pMessage = text.c_str();
        api().vkSubmitDebugUtilsMessageEXT(mImpl->Instance, error ? VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT : VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT, VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT, &data);
        return true;
    }

    void* DeviceManager::GetInstanceHandle() const
    {
        return mImpl->Instance;
    }

    bool DeviceManager::CreateSwapchain(uint64_t surface, uint32_t width, uint32_t height, bool vsync)
    {
        Impl& impl = *mImpl;
        if(!impl.Desc.EnableSwapchain || surface == 0 || impl.Surface != VK_NULL_HANDLE)
        {
            logError("vulkan", "CreateSwapchain needs DeviceDesc::EnableSwapchain, a surface, and no swapchain created before");
            return false;
        }
        impl.Surface = reinterpret_cast<VkSurfaceKHR>(surface);  // NOLINT(performance-no-int-to-ptr): GLFW gives the surface handle as a number
        impl.VSync = vsync;
        return impl.CreateSwapchainObjects(width, height);
    }

    bool DeviceManager::ResizeSwapchain(uint32_t width, uint32_t height)
    {
        Impl& impl = *mImpl;
        if(impl.Surface == VK_NULL_HANDLE)
        {
            logError("vulkan", "ResizeSwapchain without a swapchain");
            return false;
        }
        if(width == 0 || height == 0)
        {
            return true;
        }
        impl.ReleaseSwapchainImages();
        return impl.CreateSwapchainObjects(width, height);
    }

    bool DeviceManager::HasSwapchain() const
    {
        return mImpl->Swapchain != VK_NULL_HANDLE && !mImpl->Images.empty();
    }

    uint32_t DeviceManager::GetSwapchainWidth() const
    {
        return mImpl->SwapchainWidth;
    }

    uint32_t DeviceManager::GetSwapchainHeight() const
    {
        return mImpl->SwapchainHeight;
    }

    void DeviceManager::SetVSync(bool vsync)
    {
        Impl& impl = *mImpl;
        if(impl.VSync != vsync)
        {
            impl.VSync = vsync;
            //made again by the next BeginFrame, as a swapchain that no longer matches its window
            impl.SwapchainOutdated = impl.SwapchainOutdated || impl.Swapchain != VK_NULL_HANDLE;
        }
    }

    bool DeviceManager::GetVSync() const
    {
        return mImpl->VSync;
    }

    const char* DeviceManager::GetPresentModeName() const
    {
        if(mImpl->Swapchain == VK_NULL_HANDLE)
        {
            return "none";
        }
        switch(mImpl->PresentMode)
        {
        case VK_PRESENT_MODE_IMMEDIATE_KHR:
            return "immediate";
        case VK_PRESENT_MODE_MAILBOX_KHR:
            return "mailbox";
        default:
            return "fifo";
        }
    }

    uint32_t DeviceManager::GetSwapchainCreations() const
    {
        return mImpl->SwapchainCreations;
    }

    uint32_t DeviceManager::GetSampleCounts() const
    {
        return mImpl->SampleCounts;
    }

    bool DeviceManager::BeginFrame()
    {
        Impl& impl = *mImpl;
        if(impl.Surface == VK_NULL_HANDLE)
        {
            return false;
        }
        impl.FrameAcquired = false;
        // Two attempts: the second after recreating a swapchain that no longer matches the window.
        for(uint32_t attempt = 0; attempt < 2; ++attempt)
        {
            if(impl.SwapchainOutdated || !HasSwapchain())
            {
                impl.ReleaseSwapchainImages();
                if(!impl.CreateSwapchainObjects(impl.SwapchainWidth, impl.SwapchainHeight) || !HasSwapchain())
                {
                    return false;
                }
            }
            VkSemaphore semaphore = impl.AcquireSemaphores[impl.AcquireIndex];
            const VkResult result = api().vkAcquireNextImageKHR(impl.Device, impl.Swapchain, 0xffffffffffffffffull, semaphore, VK_NULL_HANDLE, &impl.ImageIndex);
            if(result == VK_ERROR_OUT_OF_DATE_KHR)
            {
                impl.SwapchainOutdated = true;
                continue;
            }
            if(result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR)
            {
                logError("vulkan", "cannot acquire a swapchain image: {}", resultName(result));
                return false;
            }
            impl.AcquireIndex = (impl.AcquireIndex + 1) % static_cast<uint32_t>(impl.AcquireSemaphores.size());
            // nvrhi adds the wait to the next command list it submits.
            impl.VulkanDevice->queueWaitForSemaphore(nvrhi::CommandQueue::Graphics, semaphore, 0);
            impl.FrameAcquired = true;
            return true;
        }
        return false;
    }

    nvrhi::IFramebuffer* DeviceManager::GetCurrentFramebuffer() const
    {
        return mImpl->FrameAcquired ? mImpl->Images[mImpl->ImageIndex].Framebuffer.Get() : nullptr;
    }

    nvrhi::ITexture* DeviceManager::GetCurrentBackBuffer() const
    {
        return mImpl->FrameAcquired ? mImpl->Images[mImpl->ImageIndex].Texture.Get() : nullptr;
    }

    bool DeviceManager::Present()
    {
        Impl& impl = *mImpl;
        if(!impl.FrameAcquired)
        {
            return false;
        }
        impl.FrameAcquired = false;
        VkSemaphore semaphore = impl.PresentSemaphores[impl.ImageIndex];
        // nvrhi signals the semaphore with its next submission; an empty one does it now. The submission is made on
        // the Vulkan device itself: nvrhi's validation wrapper returns early from a call without command lists, and
        // the semaphore would never be signaled.
        impl.VulkanDevice->queueSignalSemaphore(nvrhi::CommandQueue::Graphics, semaphore, 0);
        impl.VulkanDevice->executeCommandLists(nullptr, 0);

        VkPresentInfoKHR presentInfo = {};
        presentInfo.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
        presentInfo.waitSemaphoreCount = 1;
        presentInfo.pWaitSemaphores = &semaphore;
        presentInfo.swapchainCount = 1;
        presentInfo.pSwapchains = &impl.Swapchain;
        presentInfo.pImageIndices = &impl.ImageIndex;
        const VkResult result = api().vkQueuePresentKHR(impl.GraphicsQueue, &presentInfo);
        if(result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR)
        {
            impl.SwapchainOutdated = true;
        }
        else if(result != VK_SUCCESS)
        {
            logError("vulkan", "cannot present: {}", resultName(result));
            return false;
        }

        impl.LimitFramesInFlight();
        return true;
    }

    void DeviceManager::CompleteFrame()
    {
        mImpl->LimitFramesInFlight();
    }

    void DeviceManager::WaitIdle()
    {
        if(mImpl->NvrhiDevice != nullptr)
        {
            mImpl->NvrhiDevice->waitForIdle();
        }
    }
}
