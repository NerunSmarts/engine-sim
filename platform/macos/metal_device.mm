#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>

#include "metal_shader_source.h"
#include "yds_device.h"
#include "yds_sdl_window.h"

#include <SDL_image.h>
#include <SDL_metal.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

namespace {

constexpr NSUInteger ConstantSlotCount = 4;
constexpr NSUInteger VertexBufferSlot = ConstantSlotCount;
constexpr int TextureSlotCount = 2;
constexpr NSUInteger InlineBufferLimit = 4096;

class MetalDevice;

struct MetalContext final : ysRenderingContext {
    MetalContext() : ysRenderingContext(DeviceAPI::Metal, ysWindowSystemObject::SDLPlatform) {}
    ~MetalContext() override {
        if (view != nullptr) SDL_Metal_DestroyView(view);
    }

    SDL_MetalView view = nullptr;
    CAMetalLayer *layer = nil;

    friend class MetalDevice;
};

struct MetalTarget final : ysRenderTarget {
    MetalTarget() : ysRenderTarget(DeviceAPI::Metal) {}

    id<MTLTexture> color = nil;
    id<MTLTexture> depth = nil;

    friend class MetalDevice;
};

struct MetalBuffer final : ysGPUBuffer {
    MetalBuffer() : ysGPUBuffer(DeviceAPI::Metal) {}

    id<MTLBuffer> upload(id<MTLDevice> device) {
        if (dirty) {
            // A command buffer can still reference the previous upload.
            resource = [device newBufferWithBytes:bytes.data()
                                          length:used
                                         options:MTLResourceStorageModeShared];
            dirty = resource == nil;
        }
        return resource;
    }

    std::vector<char> bytes;
    NSUInteger used = 0;
    id<MTLBuffer> resource = nil;
    bool dirty = true;

    friend class MetalDevice;
};

struct MetalShader final : ysShader {
    MetalShader() : ysShader(DeviceAPI::Metal) {}

    id<MTLFunction> function = nil;

    friend class MetalDevice;
};

struct MetalProgram final : ysShaderProgram {
    MetalProgram() : ysShaderProgram(DeviceAPI::Metal) {}
};

struct MetalLayout final : ysInputLayout {
    MetalLayout() : ysInputLayout(DeviceAPI::Metal) {}

    MTLVertexDescriptor *descriptor = nil;
    id<MTLFunction> vertex = nil;

    struct Pipeline {
        id<MTLFunction> fragment;
        MTLPixelFormat color;
        MTLPixelFormat depth;
        id<MTLRenderPipelineState> state;
    };
    std::vector<Pipeline> pipelines;
};

struct MetalTexture final : ysTexture {
    MetalTexture() : ysTexture(DeviceAPI::Metal) {}

    id<MTLTexture> resource = nil;

    friend class MetalDevice;
};

MTLVertexFormat vertexFormat(ysRenderGeometryChannel::ChannelFormat format) {
    using Format = ysRenderGeometryChannel::ChannelFormat;
    switch (format) {
    case Format::R32G32_FLOAT: return MTLVertexFormatFloat2;
    case Format::R32G32B32_FLOAT: return MTLVertexFormatFloat3;
    case Format::R32G32B32A32_FLOAT: return MTLVertexFormatFloat4;
    case Format::R32G32B32_UINT: return MTLVertexFormatUInt3;
    case Format::R32G32B32A32_UINT: return MTLVertexFormatUInt4;
    case Format::Undefined: return MTLVertexFormatInvalid;
    }
    return MTLVertexFormatInvalid;
}

MTLPixelFormat pixelFormat(ysRenderTarget::Format format) {
    using Format = ysRenderTarget::Format;
    switch (format) {
    case Format::R8G8B8A8_UNORM: return MTLPixelFormatRGBA8Unorm;
    case Format::R32G32B32_FLOAT: return MTLPixelFormatRGBA32Float;
    case Format::R32_FLOAT: return MTLPixelFormatR32Float;
    case Format::R32_DEPTH_COMPONENT: return MTLPixelFormatDepth32Float;
    }
    return MTLPixelFormatInvalid;
}

void reportError(const char *operation, NSError *error) {
    const char *detail = error.localizedDescription.UTF8String;
    std::fprintf(stderr, "Metal %s failed: %s\n", operation, detail != nullptr ? detail : "unknown error");
}

class MetalDevice final : public ysDevice {
public:
    MetalDevice() : ysDevice(DeviceAPI::Metal) {}
    ~MetalDevice() override { delete[] m_activeTextures; }

    ysError InitializeDevice() override {
        @autoreleasepool {
            device = MTLCreateSystemDefaultDevice();
            queue = [device newCommandQueue];
            if (queue == nil) return ysError::CouldNotCreateGraphicsDevice;

            NSError *error = nil;
            NSString *source = [NSString stringWithUTF8String:MetalShaderSource];
            library = [device newLibraryWithSource:source options:nil error:&error];
            if (library == nil) {
                reportError("shader compilation", error);
                return ysError::CouldNotCreateShader;
            }

            MTLDepthStencilDescriptor *depthDescriptor = [[MTLDepthStencilDescriptor alloc] init];
            depthDescriptor.depthCompareFunction = MTLCompareFunctionLessEqual;
            depthDescriptor.depthWriteEnabled = YES;
            depthOn = [device newDepthStencilStateWithDescriptor:depthDescriptor];
            depthDescriptor.depthCompareFunction = MTLCompareFunctionAlways;
            depthDescriptor.depthWriteEnabled = NO;
            depthOff = [device newDepthStencilStateWithDescriptor:depthDescriptor];

            constexpr unsigned char white[] = {255, 255, 255, 255};
            whiteTexture = uploadTexture(1, 1, MTLPixelFormatRGBA8Unorm, white, sizeof(white));
            if (depthOn == nil || depthOff == nil || whiteTexture == nil) return ysError::OutOfMemory;

            const ysError result = InitializeTextureSlots(TextureSlotCount);
            std::fill_n(m_activeTextures, TextureSlotCount, ysTextureSlot{});
            return result;
        }
    }

    ysError DestroyDevice() override {
        Present();
        [lastSubmitted waitUntilCompleted];
        lastSubmitted = nil;
        return ysError::None;
    }

    bool CheckSupport() override { return device != nil; }

    ysError CreateRenderingContext(ysRenderingContext **result, ysWindow *window) override {
        if (result == nullptr || window == nullptr) return ysError::InvalidParameter;
        *result = nullptr;
        if (window->GetPlatform() != ysWindowSystemObject::SDLPlatform) return ysError::IncompatiblePlatforms;
        auto *sdlWindow = static_cast<ysSDLWindow *>(window)->GetSDLWindow();
        if (sdlWindow == nullptr) return ysError::InvalidParameter;

        @autoreleasepool {
            SDL_MetalView view = SDL_Metal_CreateView(sdlWindow);
            if (view == nullptr) {
                std::fprintf(stderr, "SDL_Metal_CreateView failed: %s\n", SDL_GetError());
                return ysError::CouldNotCreateContext;
            }
            CAMetalLayer *layer = (__bridge CAMetalLayer *)SDL_Metal_GetLayer(view);
            if (layer == nil) {
                SDL_Metal_DestroyView(view);
                return ysError::CouldNotCreateContext;
            }
            layer.device = device;
            layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
            layer.framebufferOnly = YES;

            auto *context = m_renderingContexts.NewGeneric<MetalContext>();
            context->m_targetWindow = window;
            context->view = view;
            context->layer = layer;
            *result = context;
            return UpdateRenderingContext(context);
        }
    }

    ysError UpdateRenderingContext(ysRenderingContext *context) override {
        if (context == nullptr) return ysError::InvalidParameter;
        auto *window = static_cast<ysSDLWindow *>(context->GetWindow())->GetSDLWindow();
        int width = 0;
        int height = 0;
        SDL_Metal_GetDrawableSize(window, &width, &height);
        if (width > 0 && height > 0) {
            static_cast<MetalContext *>(context)->layer.drawableSize = CGSizeMake(width, height);
        }
        return ysError::None;
    }

    ysError DestroyRenderingContext(ysRenderingContext *&context) override {
        if (context == m_activeContext) m_activeContext = nullptr;
        return ysDevice::DestroyRenderingContext(context);
    }

    ysError SetFaceCulling(bool enabled) override {
        culling = enabled;
        return ysError::None;
    }

    ysError SetFaceCullingMode(CullMode mode) override {
        cullMode = mode;
        return ysError::None;
    }

    ysError CreateOnScreenRenderTarget(ysRenderTarget **result, ysRenderingContext *context, bool depth) override {
        if (result == nullptr || context == nullptr) return ysError::InvalidParameter;
        *result = nullptr;
        if (context->GetAttachedRenderTarget() != nullptr) return ysError::ContextAlreadyHasRenderTarget;

        auto *target = m_renderTargets.NewGeneric<MetalTarget>();
        target->m_type = ysRenderTarget::Type::OnScreen;
        target->m_format = ysRenderTarget::Format::R8G8B8A8_UNORM;
        target->m_width = target->m_physicalWidth = context->GetWindow()->GetGameWidth();
        target->m_height = target->m_physicalHeight = context->GetWindow()->GetGameHeight();
        target->m_hasColorData = true;
        target->m_hasDepthBuffer = depth;
        target->m_associatedContext = context;
        static_cast<MetalContext *>(context)->m_attachedRenderTarget = target;
        *result = target;
        return ysError::None;
    }

    ysError CreateOffScreenRenderTarget(ysRenderTarget **result, int width, int height,
                                         ysRenderTarget::Format format, bool color, bool depth) override {
        if (result == nullptr || width <= 0 || height <= 0 || !color ||
            format == ysRenderTarget::Format::R32_DEPTH_COMPONENT) {
            return ysError::InvalidParameter;
        }
        *result = nullptr;
        auto *target = m_renderTargets.NewGeneric<MetalTarget>();
        target->m_type = ysRenderTarget::Type::OffScreen;
        target->m_format = format;
        target->m_hasColorData = color;
        target->m_hasDepthBuffer = depth;
        ysDevice::ResizeRenderTarget(target, width, height, width, height);
        target->color = makeRenderTexture(width, height, pixelFormat(format));
        if (target->color == nil) {
            m_renderTargets.Delete(target->GetIndex());
            return ysError::CouldNotCreateRenderTarget;
        }
        *result = target;
        return ysError::None;
    }

    ysError CreateSubRenderTarget(ysRenderTarget **result, ysRenderTarget *parent,
                                   int x, int y, int width, int height) override {
        if (result == nullptr || parent == nullptr || parent->GetType() == ysRenderTarget::Type::Subdivision) {
            return ysError::InvalidParameter;
        }
        auto *target = m_renderTargets.NewGeneric<MetalTarget>();
        target->m_type = ysRenderTarget::Type::Subdivision;
        target->m_parent = parent;
        target->m_format = parent->GetFormat();
        target->m_hasColorData = parent->HasColorData();
        target->m_hasDepthBuffer = parent->HasDepthBuffer();
        ysDevice::ResizeRenderTarget(target, width, height, width, height);
        RepositionRenderTarget(target, x, y);
        *result = target;
        return ysError::None;
    }

    ysError ResizeRenderTarget(ysRenderTarget *target, int width, int height, int pixelsWide, int pixelsHigh) override {
        if (target == nullptr) return ysError::InvalidParameter;
        if (target->GetType() == ysRenderTarget::Type::OffScreen && pixelsWide > 0 && pixelsHigh > 0 &&
            (pixelsWide != target->GetPhysicalWidth() || pixelsHigh != target->GetPhysicalHeight())) {
            id<MTLTexture> color = makeRenderTexture(pixelsWide, pixelsHigh, pixelFormat(target->GetFormat()));
            if (color == nil) return ysError::CouldNotCreateRenderTarget;
            auto *metalTarget = static_cast<MetalTarget *>(target);
            if (encoderTarget == metalTarget) endEncoding();
            metalTarget->color = color;
        }
        return ysDevice::ResizeRenderTarget(target, width, height, pixelsWide, pixelsHigh);
    }

    ysError DestroyRenderTarget(ysRenderTarget *&target) override {
        if (target == nullptr) return ysError::InvalidParameter;
        if (encoderTarget == target) endEncoding();
        if (m_activeRenderTarget[0] == target) m_activeRenderTarget[0] = nullptr;
        auto *context = static_cast<MetalContext *>(target->GetAssociatedContext());
        if (context != nullptr) context->m_attachedRenderTarget = nullptr;
        for (int slot = 0; slot < m_maxTextureSlots; ++slot) {
            if (m_activeTextures[slot].RenderTarget == target) m_activeTextures[slot].RenderTarget = nullptr;
        }
        return ysDevice::DestroyRenderTarget(target);
    }

    ysError SetRenderTarget(ysRenderTarget *target, int slot) override {
        if (slot != 0 && target != nullptr) return ysError::NotImplemented;
        if (slot < 0 || slot >= MaxRenderTargets) return ysError::OutOfBounds;
        return ysDevice::SetRenderTarget(target, slot);
    }

    ysError ReadRenderTarget(ysRenderTarget *, uint8_t *) override { return ysError::NotImplemented; }

    ysError ClearBuffers(const float *color) override {
        if (color == nullptr) return ysError::InvalidParameter;
        @autoreleasepool {
            const MTLClearColor clear = MTLClearColorMake(color[0], color[1], color[2], color[3]);
            beginEncoding(&clear);
        }
        return ysError::None;
    }

    ysError Present() override {
        @autoreleasepool {
            endEncoding();
            if (commands != nil) {
                if (drawable != nil) [commands presentDrawable:drawable];
                [commands addCompletedHandler:^(id<MTLCommandBuffer> completed) {
                    if (completed.status == MTLCommandBufferStatusError) {
                        reportError("render command", completed.error);
                    }
                }];
                [commands commit];
                lastSubmitted = commands;
                commands = nil;
            }
            drawable = nil;
            drawableRequested = false;
        }
        return ysError::None;
    }

    ysError CreateVertexBuffer(ysGPUBuffer **result, int size, char *data, bool mirror) override {
        return createBuffer(result, size, data, mirror, ysGPUBuffer::GPU_DATA_BUFFER);
    }

    ysError CreateIndexBuffer(ysGPUBuffer **result, int size, char *data, bool mirror) override {
        return createBuffer(result, size, data, mirror, ysGPUBuffer::GPU_INDEX_BUFFER);
    }

    ysError CreateConstantBuffer(ysGPUBuffer **result, int size, char *data, bool mirror) override {
        return createBuffer(result, size, data, mirror, ysGPUBuffer::GPU_CONSTANT_BUFFER);
    }

    ysError UseVertexBuffer(ysGPUBuffer *buffer, int stride, int offset) override {
        if (offset < 0) return ysError::OutOfBounds;
        const ysError result = ysDevice::UseVertexBuffer(buffer, stride, offset);
        if (result == ysError::None) vertexOffset = offset;
        return result;
    }

    ysError UseIndexBuffer(ysGPUBuffer *buffer, int offset) override {
        if (offset < 0 || offset % sizeof(uint16_t) != 0) return ysError::OutOfBounds;
        const ysError result = ysDevice::UseIndexBuffer(buffer, offset);
        if (result == ysError::None) indexOffset = offset;
        return result;
    }

    ysError UseConstantBuffer(ysGPUBuffer *buffer, int slot) override {
        if (slot < 0 || slot >= static_cast<int>(constantBuffers.size())) return ysError::OutOfBounds;
        const ysError result = ysDevice::UseConstantBuffer(buffer, slot);
        if (result == ysError::None) constantBuffers[slot] = static_cast<MetalBuffer *>(buffer);
        return result;
    }

    ysError EditBufferData(ysGPUBuffer *buffer, char *data) override {
        if (buffer == nullptr) return ysError::InvalidParameter;
        return EditBufferDataRange(buffer, data, buffer->GetSize(), 0);
    }

    ysError EditBufferDataRange(ysGPUBuffer *buffer, char *data, int size, int offset) override {
        if (buffer == nullptr || data == nullptr) return ysError::InvalidParameter;
        if (size < 0 || offset < 0 || offset > buffer->GetSize() || size > buffer->GetSize() - offset) {
            return ysError::OutOfBounds;
        }
        if (size == 0) return ysError::None;
        auto *metalBuffer = static_cast<MetalBuffer *>(buffer);
        std::memcpy(metalBuffer->bytes.data() + offset, data, size);
        metalBuffer->used = std::max(metalBuffer->used, static_cast<NSUInteger>(offset + size));
        metalBuffer->dirty = true;
        return ysError::None;
    }

    ysError DestroyGPUBuffer(ysGPUBuffer *&buffer) override {
        if (buffer == nullptr) return ysError::InvalidParameter;
        if (buffer == m_activeVertexBuffer) m_activeVertexBuffer = nullptr;
        if (buffer == m_activeIndexBuffer) m_activeIndexBuffer = nullptr;
        if (buffer == m_activeConstantBuffer) m_activeConstantBuffer = nullptr;
        for (auto *&constant : constantBuffers) {
            if (constant == buffer) constant = nullptr;
        }

        // The vector owns the storage returned by GetRAMMirror().
        auto *metalBuffer = static_cast<MetalBuffer *>(buffer);
        metalBuffer->m_mirrorToRAM = false;
        metalBuffer->m_RAMMirror = nullptr;
        return ysDevice::DestroyGPUBuffer(buffer);
    }

    ysError CreateVertexShader(ysShader **result, const char *, const char *name) override {
        return createShader(result, name, ysShader::ShaderType::Vertex);
    }

    ysError CreatePixelShader(ysShader **result, const char *, const char *name) override {
        return createShader(result, name, ysShader::ShaderType::Pixel);
    }

    ysError CreateShaderProgram(ysShaderProgram **result) override {
        if (result == nullptr) return ysError::InvalidParameter;
        *result = m_shaderPrograms.NewGeneric<MetalProgram>();
        return ysError::None;
    }

    ysError CreateInputLayout(ysInputLayout **result, ysShader *shader,
                              const ysRenderGeometryFormat *format) override {
        if (result == nullptr || shader == nullptr || format == nullptr) return ysError::InvalidParameter;
        *result = nullptr;

        @autoreleasepool {
            MTLVertexDescriptor *descriptor = [MTLVertexDescriptor vertexDescriptor];
            descriptor.layouts[VertexBufferSlot].stride = format->GetFormatSize();
            for (int index = 0; index < format->GetChannelCount(); ++index) {
                const auto *channel = format->GetChannel(index);
                const auto type = vertexFormat(channel->GetFormat());
                if (type == MTLVertexFormatInvalid) return ysError::IncompatibleInputFormat;
                descriptor.attributes[index].format = type;
                descriptor.attributes[index].offset = channel->GetOffset();
                descriptor.attributes[index].bufferIndex = VertexBufferSlot;
            }
            auto *layout = m_inputLayouts.NewGeneric<MetalLayout>();
            layout->descriptor = descriptor;
            layout->vertex = static_cast<MetalShader *>(shader)->function;
            *result = layout;
            return ysError::None;
        }
    }

    ysError DestroyInputLayout(ysInputLayout *&layout) override {
        if (layout == nullptr) return ysError::InvalidParameter;
        if (layout == m_activeInputLayout) m_activeInputLayout = nullptr;
        return ysDevice::DestroyInputLayout(layout);
    }

    ysError CreateTexture(ysTexture **result, const char *filename) override {
        if (result == nullptr || filename == nullptr) return ysError::InvalidParameter;
        *result = nullptr;
        using Surface = std::unique_ptr<SDL_Surface, decltype(&SDL_FreeSurface)>;
        Surface input(IMG_Load(filename), SDL_FreeSurface);
        if (!input) return ysError::CouldNotOpenTexture;
        Surface rgba(SDL_ConvertSurfaceFormat(input.get(), SDL_PIXELFORMAT_RGBA32, 0), SDL_FreeSurface);
        if (!rgba) return ysError::CouldNotOpenTexture;
        const auto *pixels = static_cast<const unsigned char *>(rgba->pixels);
        return createTexture(result, rgba->w, rgba->h, MTLPixelFormatRGBA8Unorm, pixels, rgba->pitch, filename);
    }

    ysError CreateTexture(ysTexture **result, int width, int height, const unsigned char *pixels) override {
        return createTexture(result, width, height, MTLPixelFormatRGBA8Unorm, pixels,
                             static_cast<NSUInteger>(width) * 4);
    }

    ysError CreateAlphaTexture(ysTexture **result, int width, int height, const unsigned char *pixels) override {
        return createTexture(result, width, height, MTLPixelFormatR8Unorm, pixels, width);
    }

    ysError UpdateTexture(ysTexture *texture, const unsigned char *pixels) override {
        if (texture == nullptr || pixels == nullptr) return ysError::InvalidParameter;
        auto *metalTexture = static_cast<MetalTexture *>(texture);
        const MTLPixelFormat format = metalTexture->resource.pixelFormat;
        const NSUInteger rowBytes = texture->GetWidth() * (format == MTLPixelFormatR8Unorm ? 1 : 4);
        id<MTLTexture> updated = uploadTexture(texture->GetWidth(), texture->GetHeight(), format, pixels, rowBytes);
        if (updated == nil) return ysError::CouldNotMakeShaderResourceView;
        metalTexture->resource = updated;
        return ysError::None;
    }

    ysError DestroyTexture(ysTexture *&texture) override {
        if (texture == nullptr) return ysError::InvalidParameter;
        for (int slot = 0; slot < m_maxTextureSlots; ++slot) {
            if (m_activeTextures[slot].Texture == texture) m_activeTextures[slot].Texture = nullptr;
        }
        return ysDevice::DestroyTexture(texture);
    }

    void Draw(int faceCount, int firstIndex, int baseVertex) override {
        if (faceCount <= 0 || firstIndex < 0 || m_activeShaderProgram == nullptr || m_activeInputLayout == nullptr ||
            m_activeVertexBuffer == nullptr || m_activeIndexBuffer == nullptr) return;

        @autoreleasepool {
            auto *indices = static_cast<MetalBuffer *>(m_activeIndexBuffer);
            const NSUInteger offset = indexOffset + static_cast<NSUInteger>(firstIndex) * sizeof(uint16_t);
            const NSUInteger count = static_cast<NSUInteger>(faceCount) * 3;
            if (offset > indices->used || count > (indices->used - offset) / sizeof(uint16_t)) return;

            if (!beginEncoding() || !setViewport()) return;
            id<MTLRenderPipelineState> pipeline = pipelineForDraw();
            auto *vertices = static_cast<MetalBuffer *>(m_activeVertexBuffer);
            if (vertexOffset >= vertices->used) return;
            id<MTLBuffer> vertexBuffer = vertices->upload(device);
            id<MTLBuffer> indexBuffer = indices->upload(device);
            if (pipeline == nil || vertexBuffer == nil || indexBuffer == nil) return;

            [encoder setRenderPipelineState:pipeline];
            const bool useDepth = encoderTarget->depth != nil && m_activeRenderTarget[0]->IsDepthTestEnabled();
            [encoder setDepthStencilState:useDepth ? depthOn : depthOff];
            [encoder setFrontFacingWinding:MTLWindingCounterClockwise];
            MTLCullMode cull = MTLCullModeNone;
            if (culling && cullMode != CullMode::None) {
                cull = cullMode == CullMode::Front ? MTLCullModeFront : MTLCullModeBack;
            }
            [encoder setCullMode:cull];
            [encoder setVertexBuffer:vertexBuffer offset:vertexOffset atIndex:VertexBufferSlot];
            if (!bindDrawResources()) return;
            [encoder drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                                indexCount:count
                                 indexType:MTLIndexTypeUInt16
                               indexBuffer:indexBuffer
                         indexBufferOffset:offset
                             instanceCount:1
                                baseVertex:baseVertex
                              baseInstance:0];
        }
    }

private:
    ysError createBuffer(ysGPUBuffer **result, int size, const char *data, bool mirror,
                         ysGPUBuffer::GPU_BUFFER_TYPE type) {
        if (result == nullptr || size <= 0) return ysError::InvalidParameter;
        auto *buffer = m_gpuBuffers.NewGeneric<MetalBuffer>();
        buffer->m_size = size;
        buffer->m_bufferType = type;
        buffer->bytes.resize(size);
        buffer->m_mirrorToRAM = mirror;
        buffer->m_RAMMirror = mirror ? buffer->bytes.data() : nullptr;
        if (data != nullptr) std::memcpy(buffer->bytes.data(), data, size);
        buffer->used = data != nullptr || type == ysGPUBuffer::GPU_CONSTANT_BUFFER ? size : 0;
        *result = buffer;
        return ysError::None;
    }

    ysError createShader(ysShader **result, const char *name, ysShader::ShaderType type) {
        if (result == nullptr || name == nullptr) return ysError::InvalidParameter;
        *result = nullptr;
        @autoreleasepool {
            id<MTLFunction> function = [library newFunctionWithName:[NSString stringWithUTF8String:name]];
            const MTLFunctionType expected = type == ysShader::ShaderType::Vertex ? MTLFunctionTypeVertex
                                                                                 : MTLFunctionTypeFragment;
            if (function == nil || function.functionType != expected) return ysError::CouldNotCreateShader;
            auto *shader = m_shaders.NewGeneric<MetalShader>();
            shader->function = function;
            shader->m_shaderType = type;
            std::snprintf(shader->m_shaderName, sizeof(shader->m_shaderName), "%s", name);
            *result = shader;
            return ysError::None;
        }
    }

    id<MTLTexture> makeRenderTexture(int width, int height, MTLPixelFormat format) {
        @autoreleasepool {
            auto *descriptor = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                                  width:width
                                                                                 height:height
                                                                              mipmapped:NO];
            descriptor.storageMode = MTLStorageModePrivate;
            descriptor.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
            return [device newTextureWithDescriptor:descriptor];
        }
    }

    id<MTLTexture> uploadTexture(int width, int height, MTLPixelFormat format,
                                 const unsigned char *pixels, NSUInteger rowBytes) {
        @autoreleasepool {
            auto *descriptor = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:format
                                                                                  width:width
                                                                                 height:height
                                                                              mipmapped:NO];
            descriptor.storageMode = MTLStorageModeShared;
            descriptor.usage = MTLTextureUsageShaderRead;
            id<MTLTexture> texture = [device newTextureWithDescriptor:descriptor];
            if (pixels != nullptr) {
                [texture replaceRegion:MTLRegionMake2D(0, 0, width, height)
                            mipmapLevel:0 withBytes:pixels bytesPerRow:rowBytes];
            }
            return texture;
        }
    }

    ysError createTexture(ysTexture **result, int width, int height, MTLPixelFormat format,
                          const unsigned char *pixels, NSUInteger rowBytes, const char *filename = "") {
        if (result == nullptr || width <= 0 || height <= 0) return ysError::InvalidParameter;
        *result = nullptr;
        id<MTLTexture> resource = uploadTexture(width, height, format, pixels, rowBytes);
        if (resource == nil) return ysError::CouldNotMakeShaderResourceView;
        auto *texture = m_textures.NewGeneric<MetalTexture>();
        texture->m_width = width;
        texture->m_height = height;
        texture->resource = resource;
        std::snprintf(texture->m_filename, sizeof(texture->m_filename), "%s", filename);
        *result = texture;
        return ysError::None;
    }

    void endEncoding() {
        [encoder endEncoding];
        encoder = nil;
        encoderTarget = nullptr;
    }

    bool beginEncoding(const MTLClearColor *clear = nullptr) {
        auto *target = static_cast<MetalTarget *>(GetActualRenderTarget(0));
        if (target == nullptr) return false;
        if (target == encoderTarget && clear == nullptr) return true;
        endEncoding();

        id<MTLTexture> color = target->color;
        if (target->GetType() == ysRenderTarget::Type::OnScreen) {
            auto *context = static_cast<MetalContext *>(target->GetAssociatedContext());
            if (!drawableRequested) {
                drawableRequested = true;
                SDL_Window *window = static_cast<ysSDLWindow *>(context->GetWindow())->GetSDLWindow();
                if ((SDL_GetWindowFlags(window) & SDL_WINDOW_MINIMIZED) == 0) {
                    drawable = [context->layer nextDrawable];
                }
            }
            color = drawable.texture;
        }
        if (color == nil) return false;

        if (target->HasDepthBuffer() &&
            (target->depth.width != color.width || target->depth.height != color.height)) {
            target->depth = makeRenderTexture(static_cast<int>(color.width), static_cast<int>(color.height),
                                               MTLPixelFormatDepth32Float);
            if (target->depth == nil) return false;
        }

        auto *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = color;
        pass.colorAttachments[0].loadAction = clear != nullptr ? MTLLoadActionClear : MTLLoadActionLoad;
        pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        if (clear != nullptr) pass.colorAttachments[0].clearColor = *clear;
        if (target->depth != nil) {
            pass.depthAttachment.texture = target->depth;
            pass.depthAttachment.loadAction = clear != nullptr ? MTLLoadActionClear : MTLLoadActionLoad;
            pass.depthAttachment.storeAction = MTLStoreActionStore;
            pass.depthAttachment.clearDepth = 1.0;
        }

        if (commands == nil) commands = [queue commandBuffer];
        encoder = [commands renderCommandEncoderWithDescriptor:pass];
        if (encoder == nil) return false;
        encoderTarget = target;
        colorFormat = color.pixelFormat;
        pixelWidth = color.width;
        pixelHeight = color.height;
        return true;
    }

    bool setViewport() {
        const auto *target = m_activeRenderTarget[0];
        if (encoderTarget->GetWidth() <= 0 || encoderTarget->GetHeight() <= 0 ||
            target->GetWidth() <= 0 || target->GetHeight() <= 0) return false;

        const double scaleX = static_cast<double>(pixelWidth) / encoderTarget->GetWidth();
        const double scaleY = static_cast<double>(pixelHeight) / encoderTarget->GetHeight();
        const double x = target->GetPosX() * scaleX;
        const double y = target->GetPosY() * scaleY;
        const double width = target->GetWidth() * scaleX;
        const double height = target->GetHeight() * scaleY;
        const double left = std::max(0.0, x);
        const double top = std::max(0.0, y);
        const double right = std::min(static_cast<double>(pixelWidth), x + width);
        const double bottom = std::min(static_cast<double>(pixelHeight), y + height);
        if (right <= left || bottom <= top) return false;
        [encoder setViewport:MTLViewport{x, y, width, height, 0.0, 1.0}];
        [encoder setScissorRect:MTLScissorRect{static_cast<NSUInteger>(left), static_cast<NSUInteger>(top),
                                             static_cast<NSUInteger>(right) - static_cast<NSUInteger>(left),
                                             static_cast<NSUInteger>(bottom) - static_cast<NSUInteger>(top)}];
        return true;
    }

    id<MTLRenderPipelineState> pipelineForDraw() {
        auto *layout = static_cast<MetalLayout *>(m_activeInputLayout);
        const auto *shader = static_cast<const MetalShader *>(m_activeShaderProgram->GetShader(ysShader::ShaderType::Pixel));
        if (shader == nullptr) return nil;
        const MTLPixelFormat depthFormat = encoderTarget->depth != nil ? encoderTarget->depth.pixelFormat
                                                                      : MTLPixelFormatInvalid;
        for (const auto &pipeline : layout->pipelines) {
            if (pipeline.fragment == shader->function && pipeline.color == colorFormat && pipeline.depth == depthFormat) {
                return pipeline.state;
            }
        }

        auto *descriptor = [[MTLRenderPipelineDescriptor alloc] init];
        descriptor.vertexFunction = layout->vertex;
        descriptor.fragmentFunction = shader->function;
        descriptor.vertexDescriptor = layout->descriptor;
        descriptor.depthAttachmentPixelFormat = depthFormat;
        auto *color = descriptor.colorAttachments[0];
        color.pixelFormat = colorFormat;
        color.blendingEnabled = YES;
        color.sourceRGBBlendFactor = MTLBlendFactorSourceAlpha;
        color.destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
        color.sourceAlphaBlendFactor = MTLBlendFactorSourceAlpha;
        color.destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
        NSError *error = nil;
        id<MTLRenderPipelineState> pipeline = [device newRenderPipelineStateWithDescriptor:descriptor error:&error];
        if (pipeline == nil) reportError("pipeline creation", error);
        layout->pipelines.push_back({shader->function, colorFormat, depthFormat, pipeline});
        return pipeline;
    }

    bool bindDrawResources() {
        for (NSUInteger slot = 0; slot < constantBuffers.size(); ++slot) {
            auto *buffer = constantBuffers[slot];
            if (buffer == nullptr) continue;
            if (buffer->used <= InlineBufferLimit) {
                [encoder setVertexBytes:buffer->bytes.data() length:buffer->used atIndex:slot];
                [encoder setFragmentBytes:buffer->bytes.data() length:buffer->used atIndex:slot];
            }
            else {
                id<MTLBuffer> data = buffer->upload(device);
                if (data == nil) return false;
                [encoder setVertexBuffer:data offset:0 atIndex:slot];
                [encoder setFragmentBuffer:data offset:0 atIndex:slot];
            }
        }

        for (int slot = 0; slot < m_maxTextureSlots; ++slot) {
            const auto &binding = m_activeTextures[slot];
            id<MTLTexture> texture = nil;
            if (binding.Texture != nullptr) texture = static_cast<MetalTexture *>(binding.Texture)->resource;
            if (binding.RenderTarget != nullptr) texture = static_cast<MetalTarget *>(binding.RenderTarget)->color;
            [encoder setFragmentTexture:texture != nil ? texture : whiteTexture atIndex:slot];
        }
        return true;
    }

    id<MTLDevice> device = nil;
    id<MTLCommandQueue> queue = nil;
    id<MTLLibrary> library = nil;
    id<MTLCommandBuffer> commands = nil;
    id<MTLCommandBuffer> lastSubmitted = nil;
    id<CAMetalDrawable> drawable = nil;
    id<MTLRenderCommandEncoder> encoder = nil;
    id<MTLDepthStencilState> depthOn = nil;
    id<MTLDepthStencilState> depthOff = nil;
    id<MTLTexture> whiteTexture = nil;

    std::array<MetalBuffer *, ConstantSlotCount> constantBuffers{};
    MetalTarget *encoderTarget = nullptr;
    MTLPixelFormat colorFormat = MTLPixelFormatInvalid;
    NSUInteger pixelWidth = 0;
    NSUInteger pixelHeight = 0;
    NSUInteger vertexOffset = 0;
    NSUInteger indexOffset = 0;
    bool drawableRequested = false;
    bool culling = true;
    CullMode cullMode = CullMode::Back;
};

} // namespace

ysDevice *CreateMetalDevice() {
    return new MetalDevice();
}
