# CMake kurulu olmayan ortamlar için basit derleme. Kullanım:
#   make           -> kütüphane + testler + uygulamalar
#   make test      -> birim testlerini çalıştır
#   make demo      -> vize demosunu çalıştır
#   make benchmark -> geniş faz kıyaslaması (results/*.csv)
#   make viewer    -> SDL2 görüntüleyici (isteğe bağlı, sdl2-config gerekir)
CXX      ?= c++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -pedantic -Iinclude
BUILD    := build

LIB_SRC  := $(wildcard src/*/*.cpp)
LIB_OBJ  := $(LIB_SRC:%.cpp=$(BUILD)/%.o)
TEST_SRC := $(wildcard tests/*.cpp)
TEST_OBJ := $(TEST_SRC:%.cpp=$(BUILD)/%.o)
# Ölçüm araçları: global operator new sayacı (testlere ve deneylere bağlanır)
TOOL_OBJ := $(BUILD)/tools/AllocCounter.o
CXXFLAGS += -Itools

all: $(BUILD)/aether_tests $(BUILD)/aether_demo $(BUILD)/aether_deneyler $(BUILD)/aether_benchmark $(BUILD)/aether_sim

$(BUILD)/libaether2d.a: $(LIB_OBJ)
	ar rcs $@ $^

$(BUILD)/aether_tests: $(TEST_OBJ) $(TOOL_OBJ) $(BUILD)/libaether2d.a
	$(CXX) $(CXXFLAGS) $^ -o $@

$(BUILD)/aether_demo: $(BUILD)/apps/demo_vize.o $(BUILD)/libaether2d.a
	$(CXX) $(CXXFLAGS) $^ -o $@

$(BUILD)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/aether_deneyler: $(BUILD)/apps/deneyler.o $(TOOL_OBJ) $(BUILD)/libaether2d.a
	$(CXX) $(CXXFLAGS) $^ -o $@

$(BUILD)/aether_benchmark: $(BUILD)/apps/benchmark.o $(BUILD)/libaether2d.a
	$(CXX) $(CXXFLAGS) $^ -o $@

$(BUILD)/aether_sim: $(BUILD)/apps/sim.o $(BUILD)/libaether2d.a
	$(CXX) $(CXXFLAGS) $^ -o $@

# SDL2 isteğe bağlıdır: kurulu değilse yalnızca bu hedef çalışmaz
SDL_CONFIG := $(shell command -v sdl2-config 2>/dev/null)
$(BUILD)/aether_viewer: apps/viewer_sdl.cpp apps/common/SceneView.hpp $(BUILD)/libaether2d.a
ifeq ($(SDL_CONFIG),)
	@echo "SDL2 bulunamadi (sdl2-config yok); 'brew install sdl2' ile kurup tekrar deneyin." && false
else
	$(CXX) $(CXXFLAGS) $$($(SDL_CONFIG) --cflags) apps/viewer_sdl.cpp $(BUILD)/libaether2d.a $$($(SDL_CONFIG) --libs) -o $@
endif

viewer: $(BUILD)/aether_viewer

benchmark: $(BUILD)/aether_benchmark
	@mkdir -p results
	./$(BUILD)/aether_benchmark

test: $(BUILD)/aether_tests
	./$(BUILD)/aether_tests

demo: $(BUILD)/aether_demo
	./$(BUILD)/aether_demo

clean:
	rm -rf $(BUILD)

-include $(LIB_OBJ:.o=.d) $(TEST_OBJ:.o=.d) $(wildcard $(BUILD)/apps/*.d) $(wildcard $(BUILD)/tools/*.d)

.PHONY: all test demo benchmark viewer clean
