#include "../include/engine_sim_application.h"

#include <iostream>

#if defined(_WIN32)
#include <Windows.h>
#elif defined(__APPLE__)
#define SDL_MAIN_HANDLED
#include <SDL.h>
#endif

#if defined(_WIN32)
int WINAPI WinMain(
    _In_ HINSTANCE hInstance,
    _In_opt_ HINSTANCE hPrevInstance,
    _In_ LPSTR lpCmdLine,
    _In_ int nCmdShow)
{
    (void)nCmdShow;
    (void)lpCmdLine;
    (void)hPrevInstance;

    EngineSimApplication application;
    application.initialize((void *)&hInstance, ysContextObject::DeviceAPI::DirectX11);
    application.run();
    application.destroy();

    return 0;
}
#else
int main(int argc, char **argv) {
    (void)argc;
    (void)argv;

    EngineSimApplication application;
#if defined(__APPLE__)
    SDL_SetMainReady();
    application.initialize(nullptr, ysContextObject::DeviceAPI::Metal);
#else
    application.initialize(nullptr, ysContextObject::DeviceAPI::OpenGL4_0);
#endif
    application.run();
    application.destroy();

    return 0;
}
#endif
