// Copyright (c) FRC 2559, FIRST, and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include <catch2/catch_session.hpp>
#include <wpi/hal/HAL.h>

#include <string_view>

namespace {

  bool IsCatchListCommand(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
      std::string_view arg{argv[i]};
      if (arg == "--list-tests" || arg == "--list-tags" || arg == "--list-reporters" || arg == "--list-listeners") {
        return true;
      }
    }
    return false;
  }

} // namespace

int main(int argc, char** argv) {
  if (!IsCatchListCommand(argc, argv)) {
    HAL_Initialize();
  }

  auto session = Catch::Session();

  session.configData().allowZeroTests = true;

  return session.run(argc, argv);
}
