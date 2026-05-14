#include <SFML/Graphics.hpp>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <stdexcept>
#include <unordered_set>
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
static const double DEFAULT_MSG_DROP_RATE = 0.25;
static const double DEFAULT_MSG_DUPLICATE_RATE = 0.25;
static const double DEFAULT_MSG_REORDER_RATE = 0.8;
static const double DEFAULT_MSG_DELAY_RATE = 0.4;
static const int DEFAULT_MSG_BASE_DELAY_TICKS = 1;
static const int DEFAULT_MSG_MIN_EXTRA_DELAY_TICKS = 1;
static const int DEFAULT_MSG_MAX_EXTRA_DELAY_TICKS = 25;
static const unsigned int DEFAULT_NETWORK_SEED = 12345;

namespace {

struct NetworkConfig {
    double dropRate;
    double duplicateRate;
    double reorderRate;
    double delayRate;
    int baseDelayTicks;
    int minExtraDelayTicks;
    int maxExtraDelayTicks;
    unsigned int seed;
};

struct ScheduledMessage {
    int deliverTick;
    int sequenceNumber;
    int recipientId;
    robotnet::RobotMessage msg;
};

struct RuntimeConfig {
    std::string missionPath;
    bool sleepBetweenTicks;
    bool showHelp;
    bool renderWindow;
    bool loggingEnabled;
    std::optional<int> stallTimeoutTicks;
};

constexpr const char* SANDBOX_USAGE =
    "Usage: ./sandbox [mission_number] [--no-sleep] [--headless] [--no-log] "
    "[--stress-test] [--stress-failure] [--stall-timeout-ticks N] [--help]";

constexpr int SANDBOX_STALL_TIMEOUT_EXIT_CODE = 124;

void printSandboxHelp(std::ostream& out) {
    out << SANDBOX_USAGE << "\n\n"
        << "Arguments:\n"
        << "  mission_number     Load src/mission<N>.yaml. Defaults to src/mission.yaml.\n\n"
        << "Options:\n"
        << "  --no-sleep         Do not sleep between tree ticks. Useful for stress testing.\n"
        << "  --headless         Run without opening or rendering the SFML window.\n"
        << "  --no-log           Disable simulation.log output.\n"
        << "  --stress-test      Run headless, without sleeping, and without simulation logging.\n"
        << "  --stress-failure   Load the newest stress_failures/*/mission.yaml file.\n"
        << "  --stall-timeout-ticks N\n"
        << "                     Exit with a timeout if no payload position/layer changes for N ticks.\n"
        << "  -h, -help, --help  Show this help text and exit.\n";
}

std::string findLatestStressFailureMissionPath() {
    const std::filesystem::path stressFailuresDir{"stress_failures"};
    if (!std::filesystem::exists(stressFailuresDir)) {
        throw std::runtime_error("stress_failures directory does not exist");
    }

    std::optional<std::filesystem::path> latestMissionPath;
    for (const std::filesystem::directory_entry& entry :
         std::filesystem::directory_iterator(stressFailuresDir)) {
        if (!entry.is_directory()) {
            continue;
        }

        const std::filesystem::path missionPath = entry.path() / "mission.yaml";
        if (!std::filesystem::exists(missionPath)) {
            continue;
        }

        if (!latestMissionPath.has_value() ||
            missionPath.string() > latestMissionPath->string()) {
            latestMissionPath = missionPath;
        }
    }

    if (!latestMissionPath.has_value()) {
        throw std::runtime_error("No stress failure mission found");
    }

    return latestMissionPath->string();
}

bool isPositionInBounds(const Position& pos, int rows, int cols) {
    return pos.row >= 0 && pos.row < rows &&
           pos.col >= 0 && pos.col < cols;
}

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

const PayloadState* findPayloadStateById(
    const std::vector<PayloadState>& payloadStates,
    int payloadId) {
    const auto it = std::find_if(
        payloadStates.begin(),
        payloadStates.end(),
        [&](const PayloadState& payloadState) {
            return payloadState.payload.id == payloadId;
        });
    return it == payloadStates.end() ? nullptr : &(*it);
}

int topLayerAtPosition(const std::vector<PayloadState>& payloadStates,
                       const Position& position) {
    int topLayer = -1;
    for (const PayloadState& payloadState : payloadStates) {
        if (payloadState.payload.currPos == position) {
            topLayer = std::max(topLayer, payloadState.payload.currLayer);
        }
    }
    return topLayer;
}

void crashIfPayloadMovedFromNonTopLayer(
    const std::vector<PayloadState>& previousPayloadStates,
    const std::vector<PayloadState>& currentPayloadStates) {
    for (const PayloadState& currentPayloadState : currentPayloadStates) {
        const PayloadState* previousPayloadState = findPayloadStateById(
            previousPayloadStates,
            currentPayloadState.payload.id);
        if (previousPayloadState == nullptr ||
            previousPayloadState->payload.currPos == currentPayloadState.payload.currPos) {
            continue;
        }

        const int previousTopLayer = topLayerAtPosition(
            previousPayloadStates,
            previousPayloadState->payload.currPos);
        if (previousPayloadState->payload.currLayer != previousTopLayer) {
            throw std::runtime_error(
                "Payload moved from non-top layer: payload_id=" +
                std::to_string(currentPayloadState.payload.id) +
                " from=(" +
                std::to_string(previousPayloadState->payload.currPos.row) +
                "," +
                std::to_string(previousPayloadState->payload.currPos.col) +
                ") layer=" +
                std::to_string(previousPayloadState->payload.currLayer) +
                " top_layer=" +
                std::to_string(previousTopLayer));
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

bool isMissionCompleteFromWorldState(const std::vector<PayloadState>& payloadStates,
                                     const std::vector<Robot>& robots) {
    for (const PayloadState& payloadState : payloadStates) {
        if (payloadState.payload.currPos != payloadState.payload.goalPos ||
            payloadState.payload.currLayer != payloadState.payload.goalLayer) {
            return false;
        }
    }

    for (const Robot& robot : robots) {
        if (robot.getPos() != robot.getBasePos()) {
            return false;
        }
    }

    return true;
}

bool didAnyPayloadMove(const std::vector<PayloadState>& previousPayloadStates,
                       const std::vector<PayloadState>& currentPayloadStates) {
    for (const PayloadState& currentPayloadState : currentPayloadStates) {
        const PayloadState* previousPayloadState = findPayloadStateById(
            previousPayloadStates,
            currentPayloadState.payload.id);
        if (previousPayloadState == nullptr) {
            continue;
        }

        if (previousPayloadState->payload.currPos != currentPayloadState.payload.currPos ||
            previousPayloadState->payload.currLayer != currentPayloadState.payload.currLayer) {
            return true;
        }
    }

    return false;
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

std::optional<Position> findLeaseIntersection(const Lease& leaseA, const Lease& leaseB) {
    std::unordered_set<Position> leaseAPositions;
    for (const Position& pos : leaseA.positions) {
        leaseAPositions.insert(pos);
    }

    for (const Position& pos : leaseB.positions) {
        if (leaseAPositions.find(pos) != leaseAPositions.end()) {
            return pos;
        }
    }

    return std::nullopt;
}

void checkGameState(const std::vector<Position>& previousPositions,
                    const std::vector<Robot>& robots,
                    const std::vector<Position>& terrain,
                    int rows,
                    int cols) {
    if (previousPositions.size() != robots.size()) {
        throw std::runtime_error("Game state check failed: robot count changed during loop");
    }

    for (std::size_t i = 0; i < robots.size(); ++i) {
        const Position currentI = robots[i].getPos();
        if (!isPositionInBounds(currentI, rows, cols)) {
            throw std::runtime_error(
                "Robot out of bounds: robot " +
                std::to_string(robots[i].getId()) +
                " at (" +
                std::to_string(currentI.row) + "," +
                std::to_string(currentI.col) + ")");
        }

        for (const Position& terrainPos : terrain) {
            if (isOnSegment(previousPositions[i], terrainPos, currentI)) {
                throw std::runtime_error(
                    "Robot terrain collision: robot " +
                    std::to_string(robots[i].getId()) +
                    " crossed terrain at (" +
                    std::to_string(terrainPos.row) + "," +
                    std::to_string(terrainPos.col) + ")");
            }
        }

        for (std::size_t j = i + 1; j < robots.size(); ++j) {
            const Position currentJ = robots[j].getPos();

            if (currentI == currentJ || 
                segmentsIntersect(previousPositions[i], currentI,
                                  previousPositions[j], currentJ)) {
                throw std::runtime_error(
                    "Robot collision!");
            }

            const Lease* leaseI = robots[i].getCurrLease();
            const Lease* leaseJ = robots[j].getCurrLease();
            if (leaseI != nullptr && leaseJ != nullptr) {
                const std::optional<Position> intersection =
                    findLeaseIntersection(*leaseI, *leaseJ);
                if (intersection.has_value()) {
                    throw std::runtime_error(
                        "Intersecting current leases: robot " +
                        std::to_string(robots[i].getId()) +
                        " lease_id=" + std::to_string(leaseI->id) +
                        " and robot " +
                        std::to_string(robots[j].getId()) +
                        " lease_id=" + std::to_string(leaseJ->id) +
                        " both include (" +
                        std::to_string(intersection->row) + "," +
                        std::to_string(intersection->col) + ")");
                }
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

template <typename T>
T readOptionalConfigValue(const YAML::Node& node, const std::string& key, T defaultValue) {
    if (!node || !node[key]) {
        return defaultValue;
    }
    return node[key].as<T>();
}

void validateRate(const std::string& name, double rate) {
    if (rate < 0.0 || rate > 1.0) {
        throw std::runtime_error(name + " must be between 0.0 and 1.0");
    }
}

NetworkConfig loadNetworkConfig(const YAML::Node& mission) {
    const YAML::Node networkNode = mission["network"];
    NetworkConfig config {
        readOptionalConfigValue(networkNode, "dropRate", DEFAULT_MSG_DROP_RATE),
        readOptionalConfigValue(networkNode, "duplicateRate", DEFAULT_MSG_DUPLICATE_RATE),
        readOptionalConfigValue(networkNode, "reorderRate", DEFAULT_MSG_REORDER_RATE),
        readOptionalConfigValue(networkNode, "delayRate", DEFAULT_MSG_DELAY_RATE),
        readOptionalConfigValue(networkNode, "baseDelayTicks", DEFAULT_MSG_BASE_DELAY_TICKS),
        readOptionalConfigValue(networkNode, "minExtraDelayTicks", DEFAULT_MSG_MIN_EXTRA_DELAY_TICKS),
        readOptionalConfigValue(networkNode, "maxExtraDelayTicks", DEFAULT_MSG_MAX_EXTRA_DELAY_TICKS),
        readOptionalConfigValue(networkNode, "seed", DEFAULT_NETWORK_SEED)
    };

    validateRate("network.dropRate", config.dropRate);
    validateRate("network.duplicateRate", config.duplicateRate);
    validateRate("network.reorderRate", config.reorderRate);
    validateRate("network.delayRate", config.delayRate);

    if (config.baseDelayTicks < 1) {
        throw std::runtime_error("network.baseDelayTicks must be at least 1");
    }
    if (config.minExtraDelayTicks < 0) {
        throw std::runtime_error("network.minExtraDelayTicks must be non-negative");
    }
    if (config.maxExtraDelayTicks < config.minExtraDelayTicks) {
        throw std::runtime_error(
            "network.maxExtraDelayTicks must be greater than or equal to minExtraDelayTicks");
    }

    return config;
}

bool randomEvent(double rate, std::mt19937& rng) {
    if (rate <= 0.0) {
        return false;
    }
    if (rate >= 1.0) {
        return true;
    }

    std::bernoulli_distribution distribution(rate);
    return distribution(rng);
}

int sampleDelayTicks(const NetworkConfig& config, std::mt19937& rng) {
    int delayTicks = config.baseDelayTicks;
    if (randomEvent(config.delayRate, rng)) {
        std::uniform_int_distribution<int> delayDistribution(
            config.minExtraDelayTicks,
            config.maxExtraDelayTicks);
        delayTicks += delayDistribution(rng);
    }
    return delayTicks;
}

void scheduleMessageInstance(
    std::vector<ScheduledMessage>& network,
    const robotnet::RobotMessage& msg,
    int recipientId,
    int currentTick,
    const NetworkConfig& config,
    std::mt19937& rng,
    int& nextSequenceNumber) {
    network.push_back(ScheduledMessage{
        currentTick + sampleDelayTicks(config, rng),
        nextSequenceNumber++,
        recipientId,
        msg
    });
}

void scheduleMessageWithFaults(
    std::vector<ScheduledMessage>& network,
    const robotnet::RobotMessage& msg,
    int recipientId,
    int currentTick,
    const NetworkConfig& config,
    std::mt19937& rng,
    int& nextSequenceNumber) {
    if (randomEvent(config.dropRate, rng)) {
        logLine("network dropped msg_id=" + std::to_string(msg.message_id()) +
                " from=" + std::to_string(msg.sender_id()) +
                " to=" + std::to_string(recipientId));
        return;
    }

    scheduleMessageInstance(
        network, msg, recipientId, currentTick, config, rng, nextSequenceNumber);

    if (randomEvent(config.duplicateRate, rng)) {
        scheduleMessageInstance(
            network, msg, recipientId, currentTick, config, rng, nextSequenceNumber);
        logLine("network duplicated msg_id=" + std::to_string(msg.message_id()) +
                " from=" + std::to_string(msg.sender_id()) +
                " to=" + std::to_string(recipientId));
    }
}

void enqueueOutboxMessages(
    std::vector<ScheduledMessage>& network,
    std::vector<Robot>& robots,
    int currentTick,
    const NetworkConfig& config,
    std::mt19937& rng,
    int& nextSequenceNumber) {
    for (Robot& robot : robots) {
        for (const robotnet::RobotMessage& msg : robot.getOutbox()) {
            const int recipientId = msg.recipient_id();
            if (recipientId == -1) {
                for (const Robot& recipient : robots) {
                    if (recipient.getId() != robot.getId()) {
                        scheduleMessageWithFaults(
                            network,
                            msg,
                            recipient.getId(),
                            currentTick,
                            config,
                            rng,
                            nextSequenceNumber);
                    }
                }
            } else {
                if (recipientId < 0 ||
                    recipientId >= static_cast<int>(robots.size())) {
                    throw std::runtime_error("Message recipient id is out of range");
                }
                scheduleMessageWithFaults(
                    network,
                    msg,
                    recipientId,
                    currentTick,
                    config,
                    rng,
                    nextSequenceNumber);
            }
        }
        robot.clearOutbox();
    }
}

void deliverDueMessages(
    std::vector<ScheduledMessage>& network,
    std::vector<Robot>& robots,
    int currentTick,
    const NetworkConfig& config,
    std::mt19937& rng) {
    std::vector<ScheduledMessage> dueMessages;
    std::vector<ScheduledMessage> pendingMessages;
    dueMessages.reserve(network.size());
    pendingMessages.reserve(network.size());

    for (const ScheduledMessage& scheduledMessage : network) {
        if (scheduledMessage.deliverTick <= currentTick) {
            dueMessages.push_back(scheduledMessage);
        } else {
            pendingMessages.push_back(scheduledMessage);
        }
    }

    network = std::move(pendingMessages);

    if (dueMessages.empty()) {
        return;
    }

    std::stable_sort(
        dueMessages.begin(),
        dueMessages.end(),
        [](const ScheduledMessage& lhs, const ScheduledMessage& rhs) {
            if (lhs.deliverTick != rhs.deliverTick) {
                return lhs.deliverTick < rhs.deliverTick;
            }
            return lhs.sequenceNumber < rhs.sequenceNumber;
        });

    if (randomEvent(config.reorderRate, rng)) {
        std::shuffle(dueMessages.begin(), dueMessages.end(), rng);
        logLine("network reordered " + std::to_string(dueMessages.size()) +
                " due messages");
    }

    for (const ScheduledMessage& scheduledMessage : dueMessages) {
        if (scheduledMessage.recipientId < 0 ||
            scheduledMessage.recipientId >= static_cast<int>(robots.size())) {
            throw std::runtime_error("Scheduled message recipient id is out of range");
        }
        robots[scheduledMessage.recipientId].addToInbox(scheduledMessage.msg);
    }
}

RuntimeConfig getRuntimeConfigFromArgs(int argc, char* argv[]) {
    RuntimeConfig config{"src/mission.yaml", true, false, true, true, std::nullopt};
    std::optional<std::string> missionNumber;
    bool useLatestStressFailure = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "-help" || arg == "--help") {
            config.showHelp = true;
            return config;
        }

        if (arg == "--no-sleep") {
            config.sleepBetweenTicks = false;
            continue;
        }

        if (arg == "--headless") {
            config.renderWindow = false;
            continue;
        }

        if (arg == "--no-log") {
            config.loggingEnabled = false;
            continue;
        }

        if (arg == "--stress-test") {
            config.sleepBetweenTicks = false;
            config.renderWindow = false;
            config.loggingEnabled = false;
            continue;
        }

        if (arg == "--stress-failure") {
            useLatestStressFailure = true;
            continue;
        }

        if (arg == "--stall-timeout-ticks") {
            if (i + 1 >= argc) {
                throw std::runtime_error(SANDBOX_USAGE);
            }

            const std::string value = argv[++i];
            if (value.empty() ||
                value.find_first_not_of("0123456789") != std::string::npos) {
                throw std::runtime_error(SANDBOX_USAGE);
            }

            const int stallTimeoutTicks = std::stoi(value);
            if (stallTimeoutTicks <= 0) {
                throw std::runtime_error(SANDBOX_USAGE);
            }

            config.stallTimeoutTicks = stallTimeoutTicks;
            continue;
        }

        if (arg.empty() ||
            arg.find_first_not_of("0123456789") != std::string::npos) {
            throw std::runtime_error(SANDBOX_USAGE);
        }

        if (missionNumber.has_value()) {
            throw std::runtime_error(SANDBOX_USAGE);
        }

        missionNumber = arg;
    }

    if (useLatestStressFailure && missionNumber.has_value()) {
        throw std::runtime_error(SANDBOX_USAGE);
    }

    if (useLatestStressFailure) {
        config.missionPath = findLatestStressFailureMissionPath();
        return config;
    }

    if (missionNumber.has_value()) {
        config.missionPath = "src/mission" + missionNumber.value() + ".yaml";
    }

    return config;
}

}  // namespace

int main(int argc, char* argv[]) {
    const RuntimeConfig runtimeConfig = getRuntimeConfigFromArgs(argc, argv);
    if (runtimeConfig.showHelp) {
        printSandboxHelp(std::cout);
        return 0;
    }

    if (runtimeConfig.loggingEnabled) {
        initLogFile("simulation.log");
    }
    logLine("simulation start");
    const std::string missionPath = runtimeConfig.missionPath;
    logLine("loading mission file " + missionPath);
    logLine(std::string("sleep between ticks=") +
            (runtimeConfig.sleepBetweenTicks ? "true" : "false"));
    logLine(std::string("render window=") +
            (runtimeConfig.renderWindow ? "true" : "false"));
    logLine(std::string("logging enabled=") +
            (runtimeConfig.loggingEnabled ? "true" : "false"));
    if (runtimeConfig.stallTimeoutTicks.has_value()) {
        logLine("stall timeout ticks=" +
                std::to_string(runtimeConfig.stallTimeoutTicks.value()));
    }
    YAML::Node mission = YAML::LoadFile(missionPath);
    const NetworkConfig networkConfig = loadNetworkConfig(mission);
    logLine("network config dropRate=" + std::to_string(networkConfig.dropRate) +
            " duplicateRate=" + std::to_string(networkConfig.duplicateRate) +
            " reorderRate=" + std::to_string(networkConfig.reorderRate) +
            " delayRate=" + std::to_string(networkConfig.delayRate) +
            " baseDelayTicks=" + std::to_string(networkConfig.baseDelayTicks) +
            " minExtraDelayTicks=" + std::to_string(networkConfig.minExtraDelayTicks) +
            " maxExtraDelayTicks=" + std::to_string(networkConfig.maxExtraDelayTicks) +
            " seed=" + std::to_string(networkConfig.seed));
    int rows = mission["grid"]["rows"].as<int>();
    int cols = mission["grid"]["cols"].as<int>();
    const int mapSize = rows;
    const int cellSize = 40;

    std::optional<sf::RenderWindow> window;
    std::optional<GridWorld> world;
    sf::Font payloadLabelFont;
    bool payloadLabelFontLoaded = false;
    if (runtimeConfig.renderWindow) {
        window.emplace(
            sf::VideoMode(cols * cellSize, rows * cellSize),
            "Robot Sandbox"
        );
        window->setFramerateLimit(60);
        world.emplace(rows, cols, cellSize);

        const std::vector<std::string> fontPaths = {
            "/usr/share/fonts/truetype/crosextra/Carlito-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"
        };
        for (const std::string& fontPath : fontPaths) {
            if (payloadLabelFont.loadFromFile(fontPath)) {
                payloadLabelFontLoaded = true;
                break;
            }
        }
        if (!payloadLabelFontLoaded) {
            logLine("payload label font could not be loaded");
        }
    }

    std::vector<Position> terrain;
    if (mission["terrain"]) {
        terrain.reserve(mission["terrain"].size());
        for (const auto& terrainData : mission["terrain"]) {
            Position terrainPos {
                terrainData["row"].as<int>(),
                terrainData["col"].as<int>()
            };
            if (!isPositionInBounds(terrainPos, rows, cols)) {
                throw std::runtime_error(
                    "Terrain position is outside the grid: (" +
                    std::to_string(terrainPos.row) + "," +
                    std::to_string(terrainPos.col) + ")");
            }
            terrain.push_back(terrainPos);
        }
    }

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
    std::vector<Position> robotBasePositions;
    robotBasePositions.reserve(numRobots);
    for (std::size_t i = 0; i < mission["robots"].size(); i++) {
        const auto& robotData = mission["robots"][i];
        robotBasePositions.push_back({
            robotData["start"]["row"].as<int>(),
            robotData["start"]["col"].as<int>()
        });
    }
    for (std::size_t i = 0; i < mission["robots"].size(); i++) {
        const auto& robotData = mission["robots"][i];
        int id = robotData["id"].as<int>();
        Position startPos = robotBasePositions[i];
        std::vector<Position> otherRobotBasePositions;
        otherRobotBasePositions.reserve(numRobots - 1);
        for (std::size_t j = 0; j < robotBasePositions.size(); j++) {
            if (j != i) {
                otherRobotBasePositions.push_back(robotBasePositions[j]);
            }
        }
        Robot robot = Robot(
            id,
            numRobots,
            otherRobotBasePositions,
            terrain,
            mapSize,
            startPos,
            colors[i],
            payloads);
        robots.push_back(robot);
        BT::Tree tree = createRobotBT(robots.back(), startPos);
        trees.push_back(std::move(tree));
    }
    validateRobotIdsMatchIndices(robots);
    int simulationTick = 0;
    int nextNetworkSequenceNumber = 0;
    std::mt19937 networkRng(networkConfig.seed);
    std::vector<ScheduledMessage> network;
    int lastPayloadMoveTick = 0;

    bool missionComplete = false; 

    while ((!runtimeConfig.renderWindow || window->isOpen()) && !missionComplete) {
        if (runtimeConfig.renderWindow) {
            sf::Event event;
            while (window->pollEvent(event)) {
                if (event.type == sf::Event::Closed) {
                    window->close();
                }
            }
        }

        logLine("tick " + std::to_string(simulationTick));
        std::cout << std::to_string(simulationTick) << std::endl; 
        const std::vector<PayloadState> previousPayloadStates = payloadStates;
        deliverDueMessages(
            network,
            robots,
            simulationTick,
            networkConfig,
            networkRng);
        const std::vector<Position> previousPositions = collectRobotPositions(robots);
        robotPayloadSensorUpdate(robots, payloadStates);
        for (PayloadState& payloadState : payloadStates) {
            payloadState.carrierRobotId = -1;
        }

        for (auto& tree : trees) {
            tree.tickOnce();
        }

        enqueueOutboxMessages(
            network,
            robots,
            simulationTick,
            networkConfig,
            networkRng,
            nextNetworkSequenceNumber);
        reconcilePayloadStatesFromRobots(payloadStates, robots);
        crashIfPayloadMovedFromNonTopLayer(previousPayloadStates, payloadStates);
        missionComplete = isMissionCompleteFromWorldState(payloadStates, robots);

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

        syncCarriedPayloadPositions(payloadStates, robots);
        const bool payloadMoved = didAnyPayloadMove(previousPayloadStates, payloadStates);
        if (payloadMoved) {
            lastPayloadMoveTick = simulationTick;
        } else if (!missionComplete && runtimeConfig.stallTimeoutTicks.has_value() &&
                   simulationTick - lastPayloadMoveTick >=
                       runtimeConfig.stallTimeoutTicks.value()) {
            std::cerr << "timeout: no payload movement for "
                      << runtimeConfig.stallTimeoutTicks.value()
                      << " ticks" << std::endl;
            return SANDBOX_STALL_TIMEOUT_EXIT_CODE;
        }

        if (runtimeConfig.renderWindow) {
            sf::RenderWindow& renderWindow = *window;
            GridWorld& gridWorld = *world;

            renderWindow.clear(sf::Color::Black);
            gridWorld.draw(renderWindow);

            for (const Position& terrainPos : terrain) {
                sf::RectangleShape terrainShape(
                    sf::Vector2f(gridWorld.getCellSize(), gridWorld.getCellSize())
                );
                terrainShape.setFillColor(sf::Color(120, 120, 120));
                terrainShape.setOutlineThickness(1.0f);
                terrainShape.setOutlineColor(sf::Color(80, 80, 80));
                terrainShape.setPosition(
                    terrainPos.col * gridWorld.getCellSize(),
                    terrainPos.row * gridWorld.getCellSize());
                renderWindow.draw(terrainShape);
            }

            for (const Robot& robot : robots) {
                sf::RectangleShape baseShape(
                    sf::Vector2f(gridWorld.getCellSize() * 0.5f,
                                 gridWorld.getCellSize() * 0.5f)
                );
                baseShape.setFillColor(robot.getColor());
                float x = robot.getBasePos().col * gridWorld.getCellSize() +
                          gridWorld.getCellSize() * 0.25f;
                float y = robot.getBasePos().row * gridWorld.getCellSize() +
                          gridWorld.getCellSize() * 0.25f;
                baseShape.setPosition(x, y);
                renderWindow.draw(baseShape);
            }

            for (const Robot& robot : robots) {
                sf::CircleShape shape(gridWorld.getCellSize() * 0.35f);
                shape.setFillColor(robot.getColor());
                float x = robot.getPos().col * gridWorld.getCellSize() +
                          gridWorld.getCellSize() * 0.15f;
                float y = robot.getPos().row * gridWorld.getCellSize() +
                          gridWorld.getCellSize() * 0.15f;
                shape.setPosition(x, y);
                renderWindow.draw(shape);
            }

            std::unordered_map<Position, const PayloadState*> topPayloadByPosition;
            for (const PayloadState& payloadState : payloadStates) {
                const auto topPayloadIt = topPayloadByPosition.find(payloadState.payload.currPos);
                if (topPayloadIt == topPayloadByPosition.end() ||
                    payloadState.payload.currLayer > topPayloadIt->second->payload.currLayer) {
                    topPayloadByPosition[payloadState.payload.currPos] = &payloadState;
                }
            }

            for (const auto& topPayloadEntry : topPayloadByPosition) {
                const PayloadState& payloadState = *topPayloadEntry.second;
                sf::RectangleShape boxShape(
                    sf::Vector2f(gridWorld.getCellSize() * 0.5f,
                                 gridWorld.getCellSize() * 0.5f)
                );
                boxShape.setFillColor(sf::Color(139, 69, 19));
                float x = payloadState.payload.currPos.col * gridWorld.getCellSize() +
                          gridWorld.getCellSize() * 0.25f;
                float y = payloadState.payload.currPos.row * gridWorld.getCellSize() +
                          gridWorld.getCellSize() * 0.25f;
                boxShape.setPosition(x, y);
                
                if (payloadState.payload.goalLayer != payloadState.payload.currLayer || 
                     payloadState.payload.goalPos != payloadState.payload.currPos) {
                        // std::cout << "currPos: (" + std::to_string(payloadState.payload.currPos.col)
                        // + ", " + std::to_string(payloadState.payload.currPos.row) + ")" << std::endl; 
                        // std::cout << "goalPos: (" + std::to_string(payloadState.payload.goalPos.col)
                        // + ", " + std::to_string(payloadState.payload.goalPos.row) + ")" << std::endl; 
                        // std::cout << "currLayer: (" + std::to_string(payloadState.payload.currLayer)
                        // + ")" << std::endl;
                        // std::cout << "goalLayer: (" + std::to_string(payloadState.payload.goalLayer)
                        // + ")" << std::endl;
                        renderWindow.draw(boxShape);
                        if (payloadLabelFontLoaded) {
                            sf::Text payloadLabel;
                            payloadLabel.setFont(payloadLabelFont);
                            payloadLabel.setString(std::to_string(payloadState.payload.id));
                            payloadLabel.setCharacterSize(
                                static_cast<unsigned int>(gridWorld.getCellSize() * 0.32f));
                            payloadLabel.setFillColor(sf::Color::White);
                            payloadLabel.setOutlineColor(sf::Color::Black);
                            payloadLabel.setOutlineThickness(1.0f);

                            const sf::FloatRect labelBounds = payloadLabel.getLocalBounds();
                            payloadLabel.setOrigin(
                                labelBounds.left + labelBounds.width / 2.0f,
                                labelBounds.top + labelBounds.height / 2.0f);
                            payloadLabel.setPosition(
                                x + gridWorld.getCellSize() * 0.25f,
                                y + gridWorld.getCellSize() * 0.25f);
                            renderWindow.draw(payloadLabel);
                        }
                    }
            }

            renderWindow.display();
        }

        checkGameState(previousPositions, robots, terrain, rows, cols);
        simulationTick++;
        if (runtimeConfig.sleepBetweenTicks) {
            std::this_thread::sleep_for(SLEEP_TIME);
        }
    }

    return 0;
}
