#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "Coil.h"
#include "Input.h"
#include "Register.h"

struct _modbus;
using modbus_t = _modbus;

class DeltaPLC {
public:

    DeltaPLC(
        std::string port = "/dev/ttyUSB0",
        int baudrate = 9600,
        char parity = 'N',
        int dataBits = 8,
        int stopBits = 1,
        int slaveId = 1
    );

    ~DeltaPLC() = default;

    DeltaPLC(const DeltaPLC&) = delete;
    DeltaPLC& operator=(const DeltaPLC&) = delete;

    DeltaPLC(DeltaPLC&&) = delete;
    DeltaPLC& operator=(DeltaPLC&&) = delete;

    bool connect();

    void disconnect();

    bool isConnected() const;

    bool writeRegister(Register reg, uint16_t value);
    bool readRegister(Register reg, uint16_t& value);

    bool writeCoil(Coil coil, bool state);

    bool readInput(Input input, bool& state);

    bool setTargetVolumeMl(uint16_t ml);

    bool conveyor(bool run);

    bool setInfeedGate(bool open);
    bool setOutfeedGate(bool open);

    bool armUp();
    bool armDown();

    bool startFill();
    bool stopFill();

    bool resetFault();

    bool bottlePresent(bool& present);

    bool fillComplete(bool& complete);

    bool faultActive(bool& fault);

    bool emergencyStopActive(bool& active);

    std::string lastError() const;

private:

    struct ModbusDeleter {
        void operator()(modbus_t* ctx) const;
    };

    using ModbusPtr = std::unique_ptr<modbus_t, ModbusDeleter>;

    bool writeRawRegister(int address, uint16_t value);

    bool readRawRegister(int address, uint16_t& value);

    bool writeRawCoil(int address, bool state);

    bool readRawInput(int address, bool& state);

    bool pulseCoil(Coil coil);

    void setError(const std::string& message);

    void markDisconnected(const std::string& message);

    std::string port_;
    int baudrate_;
    char parity_;
    int dataBits_;
    int stopBits_;
    int slaveId_;

    ModbusPtr ctx_;
    bool connected_;
    std::string lastError_;

    mutable std::mutex mutex_;
};
