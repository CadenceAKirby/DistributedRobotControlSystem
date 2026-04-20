CXX := g++
PROTOC := protoc

CXXFLAGS := -std=c++17 -Wall -Wextra -MMD -MP -I./src -I./BehaviorTree.CPP/include
LDFLAGS := -L./BehaviorTree.CPP/build -Wl,-rpath,$(CURDIR)/BehaviorTree.CPP/build
SFML_LIBS := -lsfml-graphics -lsfml-window -lsfml-system -lyaml-cpp
BT_LIBS := -lbehaviortree_cpp
PROTO_LIBS := -lprotobuf
BT_LIB_PATH := ./BehaviorTree.CPP/build/libbehaviortree_cpp.so

APP := sandbox
BT_APP := bt_factory
BUILD_DIR := build
OBJ_DIR := $(BUILD_DIR)/obj

PROTO_SRC := src/messages.proto
PROTO_GEN_SRCS := src/messages.pb.cc
PROTO_GEN_HDRS := src/messages.pb.h

COMMON_SRCS := src/robot.cpp src/definitions.cpp $(PROTO_GEN_SRCS)
APP_SRCS := src/start.cpp src/GridWorld.cpp $(COMMON_SRCS)
BT_SRCS := src/BTFactory.cpp $(COMMON_SRCS)

APP_OBJS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(patsubst %.cc,$(OBJ_DIR)/%.o,$(APP_SRCS)))
BT_OBJS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(patsubst %.cc,$(OBJ_DIR)/%.o,$(BT_SRCS)))
DEPS := $(APP_OBJS:.o=.d) $(BT_OBJS:.o=.d)

.PHONY: all run clean

all: $(APP)

$(APP): $(BT_LIB_PATH) $(PROTO_GEN_SRCS) $(APP_OBJS)
	$(CXX) $(APP_OBJS) -o $@ $(LDFLAGS) $(BT_LIBS) $(SFML_LIBS) $(PROTO_LIBS)

$(BT_APP): $(BT_LIB_PATH) $(PROTO_GEN_SRCS) $(BT_OBJS)
	$(CXX) $(BT_OBJS) -o $@ $(LDFLAGS) $(BT_LIBS) $(SFML_LIBS) $(PROTO_LIBS)

$(OBJ_DIR)/src/%.o: src/%.cpp $(PROTO_GEN_HDRS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJ_DIR)/src/%.o: src/%.cc $(PROTO_GEN_HDRS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(PROTO_GEN_SRCS) $(PROTO_GEN_HDRS): $(PROTO_SRC)
	$(PROTOC) --proto_path=./src --cpp_out=./src messages.proto

$(BT_LIB_PATH):
	cmake -S ./BehaviorTree.CPP -B ./BehaviorTree.CPP/build
	cmake --build ./BehaviorTree.CPP/build

run: $(APP)
	./$(APP)

clean:
	rm -f $(APP) $(BT_APP) $(APP_OBJS) $(BT_OBJS) $(DEPS) $(PROTO_GEN_SRCS) $(PROTO_GEN_HDRS)
	rm -f src/*.o src/*.d
	rm -rf $(BUILD_DIR)
	rm -rf src/src

-include $(DEPS)
