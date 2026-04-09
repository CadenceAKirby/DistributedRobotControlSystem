CXX := g++
PROTOC := protoc
CXXFLAGS := -std=c++17 -Wall -Wextra -I./src -I./BehaviorTree.CPP/include
LDFLAGS := -L./BehaviorTree.CPP/build -Wl,-rpath,$(CURDIR)/BehaviorTree.CPP/build
SFML_LIBS := -lsfml-graphics -lsfml-window -lsfml-system -lyaml-cpp
BT_LIBS := -lbehaviortree_cpp
PROTO_LIBS := -lprotobuf
BT_LIB_PATH := ./BehaviorTree.CPP/build/libbehaviortree_cpp.so

APP := sandbox
BT_APP := bt_factory

PROTO_SRC := src/messages.proto
PROTO_GEN_SRCS := src/messages.pb.cc
PROTO_GEN_HDRS := src/messages.pb.h

APP_SRCS := src/start.cpp src/robot.cpp src/GridWorld.cpp src/definitions.cpp $(PROTO_GEN_SRCS)
BT_SRCS := src/BTFactory.cpp src/robot.cpp src/definitions.cpp $(PROTO_GEN_SRCS)

.PHONY: all run clean

all: $(APP)

$(APP): $(BT_LIB_PATH) $(PROTO_GEN_SRCS) $(APP_SRCS)
	$(CXX) $(CXXFLAGS) $(APP_SRCS) -o $@ $(LDFLAGS) $(BT_LIBS) $(SFML_LIBS) $(PROTO_LIBS)

$(BT_APP): $(BT_LIB_PATH) $(PROTO_GEN_SRCS) $(BT_SRCS)
	$(CXX) $(CXXFLAGS) $(BT_SRCS) -o $@ $(LDFLAGS) $(BT_LIBS) $(SFML_LIBS) $(PROTO_LIBS)

$(PROTO_GEN_SRCS) $(PROTO_GEN_HDRS): $(PROTO_SRC)
	$(PROTOC) --proto_path=./src --cpp_out=./src messages.proto

$(BT_LIB_PATH):
	cmake -S ./BehaviorTree.CPP -B ./BehaviorTree.CPP/build
	cmake --build ./BehaviorTree.CPP/build

run: $(APP)
	./$(APP)

clean:
	rm -f $(APP) $(BT_APP) $(PROTO_GEN_SRCS) $(PROTO_GEN_HDRS)
	rm -rf src/src
