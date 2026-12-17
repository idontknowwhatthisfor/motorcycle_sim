# motorcycle_sim: built against engine_simulator's headers, unchanged (one translation unit, like it).
#
#   make            the simulator (needs SFML 3 and engine_simulator next to this folder)
#   make run        ride
#   make test       the headless physics checks
#   make meshes     the Ducati V4's mesh, inside engine_simulator
#
# ENGINE_SIM is engine_simulator's folder, SFML where SFML 3 is installed.
ENGINE_SIM ?= ../engine_simulator
ENGINE_SIM_ABS := $(abspath $(ENGINE_SIM))

CXX      ?= g++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra
LDLIBS   += -lsfml-audio -lsfml-graphics -lsfml-window -lsfml-system

ifeq ($(shell uname -s),Darwin)
SFML     ?= /opt/homebrew
CPPFLAGS += -DGL_SILENCE_DEPRECATION
LDLIBS   += -framework OpenGL
else
SFML     ?= /usr/local
LDLIBS   += -lGL -pthread
endif

CPPFLAGS += -DGL_GLEXT_PROTOTYPES -I. -I$(ENGINE_SIM_ABS) -I$(SFML)/include -DENGINE_SIM_DIR='"$(ENGINE_SIM_ABS)"'
LDFLAGS  += -L$(SFML)/lib -Wl,-rpath,$(SFML)/lib

HEADERS = $(wildcard src/*.hpp app/*.hpp) $(wildcard $(ENGINE_SIM_ABS)/src/*.hpp) \
          $(filter-out $(ENGINE_SIM_ABS)/engines/_%,$(wildcard $(ENGINE_SIM_ABS)/engines/*/*.hpp))
MESH    = $(ENGINE_SIM_ABS)/engines/ducati_v4/v4.mesh

.DEFAULT_GOAL := motorcycle_sim

motorcycle_sim: motorcycle_sim.cpp $(HEADERS) $(ENGINE_SIM_ABS)/engines/all.hpp | $(MESH)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< -o $@ $(LDFLAGS) $(LDLIBS)

$(ENGINE_SIM_ABS)/engines/all.hpp:
	$(MAKE) -C $(ENGINE_SIM_ABS) engines/all.hpp
$(MESH):
	$(MAKE) -C $(ENGINE_SIM_ABS) engines/ducati_v4/v4.mesh
meshes: $(ENGINE_SIM_ABS)/engines/all.hpp $(MESH)

run: motorcycle_sim
	./motorcycle_sim
test: motorcycle_sim
	./motorcycle_sim --test all

clean:
	rm -f motorcycle_sim

.PHONY: run test meshes clean
