// engine_simulator's headers, as one translation unit the way it builds itself. Angle brackets and the
// Makefile's -I$(ENGINE_SIM), so a header of ours with the same name is never picked up instead.
#pragma once
#include <src/common.hpp>
#include <src/model.hpp>
#include <src/physics.hpp>
#include <src/engine_type.hpp>
#include <src/engines.hpp>
#include <engines/all.hpp>
#include <src/calibration.hpp>
#include <src/sound.hpp>
// every engineType points at its --phystest, so the registry needs these defined to link
#include <src/test_car.hpp>
#include <src/test_bike.hpp>
