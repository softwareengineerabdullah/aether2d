# CMake kurulu olmayan ortamlar için basit derleme. Kullanım:
#   make          -> kütüphane + testler + vize demosu
#   make test     -> birim testlerini çalıştır
#   make demo     -> vize demosunu çalıştır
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

all: $(BUILD)/aether_tests $(BUILD)/aether_demo $(BUILD)/aether_deneyler $(BUILD)/aether_benchmark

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

.PHONY: all test demo benchmark clean
