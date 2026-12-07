#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <nvrhi/nvrhi.h>

namespace mse
{
    enum class ValidationState : uint8_t
    {
        // Validation was not asked for.
        NOT_REQUESTED,
        // The Vulkan validation layer and nvrhi's validation wrapper are active.
        ENABLED,
        // Validation was asked for, but the Vulkan validation layer is not installed. nvrhi's wrapper is still active.
        UNAVAILABLE
    };

    struct DeviceDesc
    {
        std::string ApplicationName = "mse";
        // See resolveValidationRequest.
        bool EnableValidation = false;
        // Instance extensions the caller needs, e.g. those of Window::GetRequiredInstanceExtensions.
        std::vector<std::string> InstanceExtensions;
        // Enables the swapchain device extension. Headless programs leave it off.
        bool EnableSwapchain = false;
    };

    // Whether to ask for validation: the environment variable MSE_VK_VALIDATION (0 or 1) decides if it is set;
    // otherwise `requested` or the build's default (CMake option MSE_ENABLE_VALIDATION).
    bool resolveValidationRequest(bool requested);
    // True if the environment variable MSE_REQUIRE_VALIDATION is 1: DeviceManager::Create then fails instead of
    // running without the Vulkan validation layer. Set by the CI test job, so a missing layer cannot go unnoticed.
    bool isValidationRequired();

    // Owns the Vulkan instance and device and the nvrhi device on top of them, and for windowed programs the
    // swapchain. No Vulkan SDK is involved: the Vulkan loader (libvulkan.so.1) is opened at run time. One
    // DeviceManager exists at a time. Needs Vulkan 1.3. The device is chosen by type (discrete, then integrated, then
    // virtual, then CPU); the environment variable MSE_VK_DEVICE overrides the choice with a device index, a part of
    // the device name (case-insensitive) or "type:" and a device type ("type:discrete", "type:integrated",
    // "type:virtual", "type:cpu", "type:other": the first usable device of that type), and creation fails if that
    // names no usable device - never another device instead.
    class DeviceManager
    {
        public:
        // Returns nullptr (and logs the reason) if no usable Vulkan device exists.
        static std::unique_ptr<DeviceManager> Create(const DeviceDesc& desc);
        ~DeviceManager();
        DeviceManager(const DeviceManager&) = delete;
        DeviceManager& operator=(const DeviceManager&) = delete;

        // The nvrhi device; with validation requested it is nvrhi's validation wrapper around the Vulkan device.
        nvrhi::IDevice* GetDevice() const;
        const std::string& GetDeviceName() const;
        // "discrete", "integrated", "virtual", "CPU" or "other".
        const std::string& GetDeviceType() const;

        ValidationState GetValidationState() const;
        // Messages of the Vulkan validation layer (through the debug messenger: message type validation, severity
        // warning or error) and of nvrhi (its message callback) since the device manager was created.
        uint64_t GetValidationWarningCount() const;
        uint64_t GetValidationErrorCount() const;
        uint64_t GetValidationMessageCount() const;
        // Sends a message of type validation through the Vulkan debug messenger, as the validation layer would. Tests
        // use it to check that messages are counted. Returns false if no messenger exists (validation not requested
        // or the debug utils extension is missing).
        bool SubmitDebugMessage(bool error, const std::string& text);

        // The VkInstance, for Window::CreateSurface.
        void* GetInstanceHandle() const;

        // Creates the swapchain for a surface (a VkSurfaceKHR from Window::CreateSurface) and takes ownership of the
        // surface. Needs DeviceDesc::EnableSwapchain. Returns false (and logs the reason) on failure.
        bool CreateSwapchain(uint64_t surface, uint32_t width, uint32_t height, bool vsync);
        // Recreates the swapchain after the window size changed. A size of zero (minimized window) is accepted and
        // leaves the swapchain as it is.
        bool ResizeSwapchain(uint32_t width, uint32_t height);
        bool HasSwapchain() const;
        uint32_t GetSwapchainWidth() const;
        uint32_t GetSwapchainHeight() const;
        // Vsync on (FIFO) or off (IMMEDIATE, else MAILBOX, else FIFO where the surface offers nothing else). A change
        // is taken by the next BeginFrame, which makes the swapchain again (as for one that is out of date); without
        // a swapchain it is only stored (CreateSwapchain sets it from its own argument).
        void SetVSync(bool vsync);
        bool GetVSync() const;
        // How the swapchain presents: "fifo", "immediate", "mailbox", or "none" without a swapchain.
        const char* GetPresentModeName() const;
        // Swapchains made since the device manager was created (the first, and every one made again).
        uint32_t GetSwapchainCreations() const;

        // The sample counts of multisampling that the device offers for both color and depth attachments, as
        // VkSampleCountFlags (the bit of a count is the count: 1 | 4 | 8 on lavapipe, 1 | 2 | 4 | 8 on many GPUs).
        uint32_t GetSampleCounts() const;

        // Acquires the next swapchain image. Returns false if there is none to draw into this frame (minimized window,
        // or the swapchain could not be recreated): the caller skips rendering and Present.
        bool BeginFrame();
        // Valid between BeginFrame and Present.
        nvrhi::IFramebuffer* GetCurrentFramebuffer() const;
        nvrhi::ITexture* GetCurrentBackBuffer() const;
        // Presents the image acquired by BeginFrame and ends the frame like CompleteFrame.
        bool Present();
        // Ends a frame that is not presented (offscreen rendering): if two earlier frames are still unfinished on the
        // device, waits for the older one, then releases the resources that are no longer in use. Every frame of a
        // loop must end with Present or CompleteFrame; otherwise work can queue up on the device without bound.
        void CompleteFrame();

        // Waits until the device has finished all submitted work.
        void WaitIdle();

        private:
        struct Impl;

        DeviceManager();

        std::unique_ptr<Impl> mImpl;
    };
}
