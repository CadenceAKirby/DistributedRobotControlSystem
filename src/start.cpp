#include <SFML/Graphics.hpp>
#include <algorithm>
#include <chrono>
#include <optional>
#include <string>
#include <thread>
#include <stdexcept>
#include <vector>
#include "robot.h"
#include "GridWorld.h"
#include "BTFactory.cpp"
#include <yaml-cpp/yaml.h>
#include "messages.pb.h"
#include "definitions.h"
#include "logger.h"

static const int MAX_ROBOTS = 8; 
static const auto SLEEP_TIME = std::chrono::milliseconds(100);
static const float MSG_DROP_RATE = 0.25; 

namespace {

std::vector<Position> collectRobotPositions(const std::vector<Robot>& robots) {
    std::vector<Position> positions;
    positions.reserve(robots.size());
    for (const Robot& robot : robots) {
        positions.push_back(robot.getPos());
    }
    return positions;
}

bool isLaterLamportStamp(const LamportStamp& lhs, const LamportStamp& rhs) {
    if (lhs.clock != rhs.clock) {
        return lhs.clock > rhs.clock;
    }
    return lhs.senderId > rhs.senderId;
}

void reconcilePayloadStatesFromRobots(std::vector<PayloadState>& payloadStates,
                                      const std::vector<Robot>& robots) {
    for (PayloadState& payloadState : payloadStates) {
        LamportStamp bestStamp{-1, -1};
        bool found = false;

        for (const Robot& robot : robots) {
            const auto payloadIt = robot.getPayloads().find(payloadState.payload.id);
            if (payloadIt == robot.getPayloads().end()) {
                continue;
            }

            const auto clockIt = robot.getPayloadId2LampClock().find(payloadState.payload.id);
            if (clockIt == robot.getPayloadId2LampClock().end()) {
                continue;
            }

            const LamportStamp candidateStamp = clockIt->second;
            if (!found || isLaterLamportStamp(candidateStamp, bestStamp)) {
                payloadState.payload.currPos = payloadIt->second.payload.currPos;
                payloadState.payload.currLayer = payloadIt->second.payload.currLayer;
                bestStamp = candidateStamp;
                found = true;
            }
        }
    }
}

void syncCarriedPayloadPositions(std::vector<PayloadState>& payloadStates,
                                 const std::vector<Robot>& robots) {
    for (PayloadState& payloadState : payloadStates) {
        if (payloadState.carrierRobotId == -1) {
            continue;
        }

        const auto robotIt = std::find_if(
            robots.begin(),
            robots.end(),
            [&](const Robot& robot) {
                return robot.getId() == payloadState.carrierRobotId;
            });

        if (robotIt != robots.end()) {
            payloadState.payload.currPos = robotIt->getPos();
        }
    }
}

void robotPayloadSensorUpdate(std::vector<Robot>& robots, 
                            const std::vector<PayloadState>& payloadStates) {
    for (Robot& robot : robots) {
        std::vector<SensorData> sensorInput;
        const Position robotPos = robot.getPos();

        for (int rowDelta = -1; rowDelta <= 1; ++rowDelta) {
            for (int colDelta = -1; colDelta <= 1; ++colDelta) {
                const Position sensedPos{
                    robotPos.row + rowDelta,
                    robotPos.col + colDelta
                };

                if (sensedPos.row < 0 || sensedPos.col < 0 ||
                    sensedPos.row >= robot.getMapSize() ||
                    sensedPos.col >= robot.getMapSize()) {
                    continue;
                }

                std::vector<Payload> payloadsAtPos;
                for (const PayloadState& payloadState : payloadStates) {
                    if (payloadState.payload.currPos == sensedPos) {
                        payloadsAtPos.push_back(payloadState.payload);
                    }
                }

                sensorInput.push_back(
                    SensorData{sensedPos, std::move(payloadsAtPos), robot.getId()});
            }
        }

        robot.setSensorInput(std::move(sensorInput));
    }
}

long long crossProduct(const Position& a, const Position& b, const Position& c) {
    const long long abRow = b.row - a.row;
    const long long abCol = b.col - a.col;
    const long long acRow = c.row - a.row;
    const long long acCol = c.col - a.col;
    return abRow * acCol - abCol * acRow;
}

bool isBetween(int value, int endA, int endB) {
    return value >= std::min(endA, endB) && value <= std::max(endA, endB);
}

bool isOnSegment(const Position& start, const Position& point, const Position& end) {
    return crossProduct(start, end, point) == 0 &&
           isBetween(point.row, start.row, end.row) &&
           isBetween(point.col, start.col, end.col);
}

bool segmentsIntersect(const Position& startA, const Position& endA,
                       const Position& startB, const Position& endB) {
    const long long cross1 = crossProduct(startA, endA, startB);
    const long long cross2 = crossProduct(startA, endA, endB);
    const long long cross3 = crossProduct(startB, endB, startA);
    const long long cross4 = crossProduct(startB, endB, endA);

    if (((cross1 > 0 && cross2 < 0) || (cross1 < 0 && cross2 > 0)) &&
        ((cross3 > 0 && cross4 < 0) || (cross3 < 0 && cross4 > 0))) {
        return true;
    }

    return (cross1 == 0 && isOnSegment(startA, startB, endA)) ||
           (cross2 == 0 && isOnSegment(startA, endB, endA)) ||
           (cross3 == 0 && isOnSegment(startB, startA, endB)) ||
           (cross4 == 0 && isOnSegment(startB, endA, endB));
}

void checkGameState(const std::vector<Position>& previousPositions,
                    const std::vector<Robot>& robots) {
    if (previousPositions.size() != robots.size()) {
        throw std::runtime_error("Game state check failed: robot count changed during loop");
    }

    for (std::size_t i = 0; i < robots.size(); ++i) {
        const Position currentI = robots[i].getPos();
        for (std::size_t j = i + 1; j < robots.size(); ++j) {
            const Position currentJ = robots[j].getPos();

            if (currentI == currentJ || 
                segmentsIntersect(previousPositions[i], currentI,
                                  previousPositions[j], currentJ)) {
                throw std::runtime_error(
                    "Robot collision!");
            }
        }
    }
}

void validateRobotIdsMatchIndices(const std::vector<Robot>& robots) {
    for (std::size_t i = 0; i < robots.size(); ++i) {
        if (robots[i].getId() != static_cast<int>(i)) {
            throw std::runtime_error(
                "Robot id does not match its index in the robots vector");
        }
    }
}

void sendOneMsg(robotnet::RobotMessage msg, std::vector<Robot>& robots, 
                int recipientId) {
    robots[recipientId].addToInbox(msg);
}

void massSendMsg(robotnet::RobotMessage msg, std::vector<Robot>& robots, int senderId) {
    for (Robot& recipient : robots) {
        // Don't send to self
        if (recipient.getId() != senderId) {
            recipient.addToInbox(msg); 
        }
    }
}

// void sendMsg(robotnet::RobotMessage msg, std::vector<Robot>& robots, 
//             int recipientId, int senderId) {
//     if (recipientId == -1) {
//         for (Robot& recipient : robots) {
//             // Don't send to self
//             if (recipient.getId() != senderId) {
//                 recipient.addToInbox(msg); 
//             }
//         }
//     } else {
//         robots[recipientId].addToInbox(msg);
//     }
// }

std::string getMissionPathFromArgs(int argc, char* argv[]) {
    if (argc == 1) {
        return "src/mission.yaml";
    }

    if (argc != 2) {
        throw std::runtime_error("Usage: ./sandbox [mission_number]");
    }

    const std::string missionNumber = argv[1];
    if (missionNumber.empty() ||
        missionNumber.find_first_not_of("0123456789") != std::string::npos) {
        throw std::runtime_error("Mission argument must be a number");
    }

    return "src/mission" + missionNumber + ".yaml";
}

}  // namespace

int main(int argc, char* argv[]) {
    initLogFile("simulation.log");
    logLine("simulation start");
    const std::string missionPath = getMissionPathFromArgs(argc, argv);
    logLine("loading mission file " + missionPath);
    YAML::Node mission = YAML::LoadFile(missionPath);
    int rows = mission["grid"]["rows"].as<int>();
    int cols = mission["grid"]["cols"].as<int>();
    const int mapSize = rows;
    const int cellSize = 50;

    sf::RenderWindow window(
        sf::VideoMode(cols * cellSize, rows * cellSize),
        "Robot Sandbox"
    );
    window.setFramerateLimit(60);

    GridWorld world(rows, cols, cellSize);

    std::vector<PayloadState> payloadStates;
    payloadStates.reserve(mission["payloads"].size());
    for (const auto& payloadData : mission["payloads"]) {
        Payload payload {
            payloadData["id"].as<int>(),
            {
                payloadData["start"]["row"].as<int>(),
                payloadData["start"]["col"].as<int>()
            },
            payloadData["start"]["layer"].as<int>(),
            {
                payloadData["goal"]["row"].as<int>(),
                payloadData["goal"]["col"].as<int>()
            },
            payloadData["goal"]["layer"].as<int>()
        };
        payloadStates.push_back(PayloadState{payload, -1});
    }

    std::unordered_map<int, PayloadState> payloads;
    payloads.reserve(payloadStates.size());
    for (const PayloadState& payloadState : payloadStates) {
        payloads.insert({payloadState.payload.id, payloadState});
    }

    std::vector<sf::Color> colors = {
        sf::Color::Red,
        sf::Color::Blue,
        sf::Color::Green,
        sf::Color::Yellow,
        sf::Color::Magenta,
        sf::Color::Cyan,
        sf::Color(255, 165, 0),   // orange
        sf::Color(128, 0, 128)    // purple
    };
    std::vector<BT::Tree> trees;
    std::vector<Robot> robots;
    robots.reserve(MAX_ROBOTS);
    trees.reserve(MAX_ROBOTS);
    const int numRobots = static_cast<int>(mission["robots"].size());
    for (std::size_t i = 0; i < mission["robots"].size(); i++) {
        const auto& robotData = mission["robots"][i];
        int id = robotData["id"].as<int>();
        int startRow = robotData["start"]["row"].as<int>();
        int startCol = robotData["start"]["col"].as<int>();
        Robot robot = Robot(id, numRobots, mapSize, {startRow, startCol}, colors[i], payloads);
        robots.push_back(robot);
        BT::Tree tree = createRobotBT(robots.back(), {startRow, startCol});
        trees.push_back(std::move(tree));
    }
    validateRobotIdsMatchIndices(robots);
    int simulationTick = 0;

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed) {
                window.close();
            }
        }

        logLine("tick " + std::to_string(simulationTick));
        const std::vector<Position> previousPositions = collectRobotPositions(robots);
        robotPayloadSensorUpdate(robots, payloadStates);
        for (PayloadState& payloadState : payloadStates) {
            payloadState.carrierRobotId = -1;
        }

        for (auto& tree : trees) {
            tree.tickOnce();
        }
        for (Robot& robot : robots) {
            for (robotnet::RobotMessage msg : robot.getOutbox()) {
                int recipientId = msg.recipient_id();
                if (recipientId == -1) {
                    massSendMsg(msg, robots, robot.getId());
                } else {
                    sendOneMsg(msg, robots, recipientId);
                }
            }
            robot.clearOutbox(); 
        }
        reconcilePayloadStatesFromRobots(payloadStates, robots);

        for (Robot& robot : robots) {
            if (!robot.isCarryTask()) {
                continue;
            }

            Carrying& carryTask = std::get<Carrying>(robot.getTask());
            const auto payloadStateIt = std::find_if(
                payloadStates.begin(),
                payloadStates.end(),
                [&](const PayloadState& payloadState) {
                    return payloadState.payload.id == carryTask.payloadId;
                });

            if (payloadStateIt != payloadStates.end()) {
                payloadStateIt->carrierRobotId = robot.getId();
            }
        }

        window.clear(sf::Color::Black);
        world.draw(window);

        for (const Robot& robot : robots) {
            sf::RectangleShape baseShape(
                sf::Vector2f(world.getCellSize() * 0.5f, world.getCellSize() * 0.5f)
            );
            baseShape.setFillColor(robot.getColor());
            float x = robot.getBasePos().col * world.getCellSize() +
                      world.getCellSize() * 0.25f;
            float y = robot.getBasePos().row * world.getCellSize() +
                      world.getCellSize() * 0.25f;
            baseShape.setPosition(x, y);
            window.draw(baseShape);
        }

        for (const Robot& robot : robots) {
            sf::CircleShape shape(world.getCellSize() * 0.35f);
            shape.setFillColor(robot.getColor());
            float x = robot.getPos().col * world.getCellSize() + world.getCellSize() * 0.15f;
            float y = robot.getPos().row * world.getCellSize() + world.getCellSize() * 0.15f;
            shape.setPosition(x, y);
            window.draw(shape);
        }
        syncCarriedPayloadPositions(payloadStates, robots);
        for (const PayloadState& payloadState : payloadStates) {
            sf::RectangleShape boxShape(
                sf::Vector2f(world.getCellSize() * 0.5f, world.getCellSize() * 0.5f)
            );
            boxShape.setFillColor(sf::Color(139, 69, 19));
            float x = payloadState.payload.currPos.col * world.getCellSize() +
                      world.getCellSize() * 0.25f;
            float y = payloadState.payload.currPos.row * world.getCellSize() +
                      world.getCellSize() * 0.25f;
            boxShape.setPosition(x, y);
            window.draw(boxShape);
        }

        window.display();
        checkGameState(previousPositions, robots);
        simulationTick++;
        std::this_thread::sleep_for(SLEEP_TIME);
    }

    return 0;
}
