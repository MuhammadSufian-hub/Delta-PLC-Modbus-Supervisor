#include "../include/DeltaPLC.h"

#include <chrono>
#include <iostream>
#include <thread>

using namespace std::chrono_literals;

bool waitForBottle(DeltaPLC& plc, std::chrono::seconds timeout) {
    std::cout << "[WAIT] Waiting for bottle at filling position...\n";

    const auto start = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() - start < timeout) {
        bool present = false;

        if (!plc.bottlePresent(present)) {
            std::cerr << "[ERROR] Failed to read bottle sensor: "
                      << plc.lastError() << "\n";
            return false;
        }

        if (present) {
            std::cout << "[OK] Bottle detected\n";
            return true;
        }

        std::this_thread::sleep_for(100ms);
    }

    std::cerr << "[ERROR] Timeout waiting for bottle\n";
    return false;
}

bool waitForFillComplete(DeltaPLC& plc, std::chrono::seconds timeout) {
    std::cout << "[WAIT] Filling...\n";

    const auto start = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() - start < timeout) {
        bool complete = false;

        if (!plc.fillComplete(complete)) {
            std::cerr << "[ERROR] Failed to read fill complete signal: "
                      << plc.lastError() << "\n";
            return false;
        }

        if (complete) {
            std::cout << "[OK] Fill complete\n";
            return true;
        }

        std::this_thread::sleep_for(100ms);
    }

    std::cerr << "[ERROR] Timeout waiting for fill complete\n";
    return false;
}

bool checkSafety(DeltaPLC& plc) {
    bool estop = false;
    bool fault = false;

    if (!plc.emergencyStopActive(estop)) {
        std::cerr << "[ERROR] Failed to read emergency stop: "
                  << plc.lastError() << "\n";
        return false;
    }

    if (!plc.faultActive(fault)) {
        std::cerr << "[ERROR] Failed to read fault status: "
                  << plc.lastError() << "\n";
        return false;
    }

    if (estop) {
        std::cerr << "[STOP] Emergency stop is active\n";
        return false;
    }

    if (fault) {
        std::cerr << "[STOP] PLC fault is active\n";
        return false;
    }

    return true;
}

bool runOneBottleCycle(DeltaPLC& plc) {
    std::cout << "\n========================================\n";
    std::cout << "[CYCLE] Starting new bottle cycle\n";
    std::cout << "========================================\n";

    if (!checkSafety(plc)) return false;

    std::cout << "[STEP 1] Closing both gates\n";
    if (!plc.setInfeedGate(false)) return false;
    if (!plc.setOutfeedGate(false)) return false;

    std::this_thread::sleep_for(500ms);

    std::cout << "[STEP 2] Setting target volume to 1000 ml\n";
    if (!plc.setTargetVolumeMl(1000)) return false;

    std::cout << "[STEP 3] Starting conveyor\n";
    if (!plc.conveyor(true)) return false;

    std::cout << "[STEP 4] Opening infeed gate to let one bottle through\n";
    if (!plc.setInfeedGate(true)) return false;

    std::this_thread::sleep_for(800ms);

    std::cout << "[STEP 5] Closing infeed gate\n";
    if (!plc.setInfeedGate(false)) return false;

    if (!waitForBottle(plc, 10s)) return false;

    std::cout << "[STEP 6] Stopping conveyor\n";
    if (!plc.conveyor(false)) return false;

    std::this_thread::sleep_for(500ms);

    std::cout << "[STEP 7] Moving filling arm down\n";
    if (!plc.armDown()) return false;

    std::this_thread::sleep_for(1s);

    std::cout << "[STEP 8] Starting 1000 ml fill\n";
    if (!plc.startFill()) return false;

    if (!waitForFillComplete(plc, 30s)) {
        plc.stopFill();
        return false;
    }

    std::cout << "[STEP 9] Moving filling arm up\n";
    if (!plc.armUp()) return false;

    std::this_thread::sleep_for(1s);

    std::cout << "[STEP 10] Starting conveyor to move filled bottle out\n";
    if (!plc.conveyor(true)) return false;

    std::cout << "[STEP 11] Opening outfeed gate\n";
    if (!plc.setOutfeedGate(true)) return false;

    std::this_thread::sleep_for(1200ms);

    std::cout << "[STEP 12] Closing outfeed gate\n";
    if (!plc.setOutfeedGate(false)) return false;

    std::cout << "[STEP 13] Bottle cycle complete\n";

    return true;
}

int main() {

    DeltaPLC plc(
        "/dev/ttyUSB0",
        9600,
        'N',
        8,
        1,
        1
    );

    std::cout << "[INIT] Connecting to PLC...\n";

    if (!plc.connect()) {
        std::cerr << "[ERROR] Could not connect to PLC: "
                  << plc.lastError() << "\n";
        return 1;
    }

    std::cout << "[OK] Connected to PLC\n";

    std::cout << "[INIT] Resetting machine outputs\n";
    plc.conveyor(false);
    plc.setInfeedGate(false);
    plc.setOutfeedGate(false);
    plc.armUp();
    plc.stopFill();

    while (true) {
        if (!runOneBottleCycle(plc)) {
            std::cerr << "\n[FAULT] Cycle failed: "
                      << plc.lastError() << "\n";

            std::cerr << "[SAFE] Stopping conveyor and fill\n";
            plc.stopFill();
            plc.conveyor(false);
            plc.setInfeedGate(false);
            plc.setOutfeedGate(false);
            plc.armUp();

            return 1;
        }

        std::cout << "[LOOP] Preparing for next bottle...\n";
        std::this_thread::sleep_for(500ms);
    }

    return 0;
}
