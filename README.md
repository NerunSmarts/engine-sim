## Title

**Engine Simulator · Test Cell**

Jonah Gjersvig · Computer Graphics Final Project

![The Test Cell dashboard on macOS with the Nissan Altima preset and live CVT ratio graph](docs/public/screenshots/test-cell.png)

## Description

I wanted to make it possible to hear and see how different engines and drivetrains respond to the same input. Test Cell turns throttle, acceleration, and boost into a live dashboard and synthesized engine sound. The first preset is a Nissan Altima with an Xtronic continuously variable transmission (CVT). Its dashboard shows the current transmission ratio and the last six seconds of changes. Switching to the Volkswagen EA888 or Dodge Hellcat presets brings up a boost/vacuum gauge and lets you hear the turbocharger or supercharger.

I built on [Ange Yaghi’s Engine Simulator](https://github.com/ange-yaghi/engine-sim), which provides the original simulation, engine visuals, and audio system. My fork adds Linux and macOS support, analog gamepad controls, CVT and torque-converter behavior, turbochargers and superchargers, additional engine presets, and the Test Cell theme and ratio display. The new display is drawn from live simulation values, and the theme is defined in a script. I used Codex to help implement the showcase and prepare the submission. The original license is included. [Fork on GitHub](https://github.com/NerunSmarts/engine-sim) · [License](LICENSE)

## Setup

Use the extracted Canvas source zip or clone [the fork](https://github.com/NerunSmarts/engine-sim). Run the commands for your system from the project root. The first build may download GoogleTest and, on macOS, sse2neon.

### macOS

Install the Xcode Command Line Tools if needed, then install the build dependencies with Homebrew.

```sh
xcode-select --install
brew install cmake pkgconf sdl2 sdl2_image boost bison flex
./scripts/build-macos.sh
./build/macos/engine-sim-app
```

The macOS port uses a native Metal renderer and SDL2 for input and audio.

### Linux

On Arch Linux or CachyOS, install the build dependencies and run the build script.

```sh
sudo pacman -S --needed git base-devel cmake pkgconf flex bison \
  sdl2-compat sdl2_image boost libglvnd mesa vulkan-headers vulkan-icd-loader
./scripts/build-linux.sh
./build/engine-sim-app
```

The Linux port uses SDL2 and OpenGL. The C++ application uses CMake and Piranha engine scripts on both platforms.

### Try it

| Action | Keyboard | Xbox-style controller |
| --- | --- | --- |
| Toggle ignition | A | X |
| Crank the starter | Hold S | Hold A |
| Engage Drive from Neutral | Up arrow | Right bumper |
| Reduce throttle or lift | Release the throttle key | Release right trigger |
| Apply part or full throttle | W or E for part throttle, R for full | Right trigger |
| Toggle the dyno | D | Y |

1. Start the Altima, engage Drive, and use part throttle to build speed. Apply more throttle, then lift and watch the CVT ratio trace. The speed gauge and engine sound give you two other cues for what the transmission is doing.
2. Click **Load Engine** and choose `assets/engines/vw/ea888_i4.mr`. Start the engine and apply throttle under load to see the boost gauge and hear the turbo spool.
3. Click **Load Engine** again to return to `assets/engines/nissan/pr25dd_i4.mr`. The small **CVT** graph restores the full ratio trace if you have another scope selected.

## Reflection

The most interesting part of the CVT was deciding how it should respond when I moved the throttle. A ratio that immediately follows the throttle misses the pause before kickdown and the way the RPM can hang for a moment after a lift. I modeled those behaviors and used acceleration, kickdown, and throttle-release tests to check them. The six-second trace makes those transitions something I can see while I drive, alongside what I hear.

I would add a synchronized throttle trace and compare the two signals using the same input sequence on a CVT and a stepped transmission. For future versions of the assignment, a short demo alongside the README would give projects that use sound and input a way to show how they behave on the grader’s machine.

| Contribution | Code or asset |
| --- | --- |
| CVT and torque-converter behavior | [Transmission code](src/transmission.cpp) · [CVT tests](test/linux_port_tests.cpp) |
| Forced induction | [Turbocharger and supercharger models](src/forced_induction.cpp) |
| Dashboard and live ratio trace | [Oscilloscope cluster](src/oscilloscope_cluster.cpp) · [Test Cell theme](assets/themes/test_cell.mr) |
| macOS port | [Metal device](platform/macos/metal_device.mm) |
