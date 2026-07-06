#include "DeltaPLC.h"

#include <modbus/modbus.h>

#include <cerrno>
#include <cstring>
#include <thread>
#include <chrono>
#include <utility>

void DeltaPLC::ModbusDeleter::operator()(modbus_t* ctx) const {
    if (ctx) {
        modbus_close(ctx);
        modbus_free(ctx);
    }
}

DeltaPLC::DeltaPLC(
    std::string port,
    int baudrate,
    char parity,
    int dataBits,
    int stopBits,
    int slaveId
)
    : port_(std::move(port)),
      baudrate_(baudrate),
      parity_(parity),
      dataBits_(dataBits),
      stopBits_(stopBits),
      slaveId_(slaveId),
      ctx_(nullptr),
      connected_(false) {}

bool DeltaPLC::connect() {
    std::lock_guard<std::mutex> lock(mutex_);

    ctx_.reset();
    connected_ = false;

    modbus_t* raw = modbus_new_rtu(
        port_.c_str(),
        baudrate_,
        parity_,
        dataBits_,
        stopBits_
    );

    if (!raw) {
        setError("Failed to create Modbus RTU context");
        return false;
    }

    ctx_.reset(raw);

    if (modbus_set_slave(ctx_.get(), slaveId_) == -1) {
        setError(modbus_strerror(errno));
        ctx_.reset();
        return false;
    }

    modbus_set_response_timeout(ctx_.get(), 1, 0);

    if (modbus_connect(ctx_.get()) == -1) {
        setError(modbus_strerror(errno));
        ctx_.reset();
        return false;
    }

    connected_ = true;
    lastError_.clear();
    return true;
}

void DeltaPLC::disconnect() {
    std::lock_guard<std::mutex> lock(mutex_);
    ctx_.reset();
    connected_ = false;
}

bool DeltaPLC::isConnected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_ && ctx_;
}

bool DeltaPLC::writeRegister(Register reg, uint16_t value) {
    return writeRawRegister(static_cast<int>(reg), value);
}

bool DeltaPLC::readRegister(Register reg, uint16_t& value) {
    return readRawRegister(static_cast<int>(reg), value);
}

bool DeltaPLC::writeCoil(Coil coil, bool state) {
    return writeRawCoil(static_cast<int>(coil), state);
}

bool DeltaPLC::readInput(Input input, bool& state) {
    return readRawInput(static_cast<int>(input), state);
}

bool DeltaPLC::setTargetVolumeMl(uint16_t ml) {
    if (ml < 500 || ml > 1000) {
        setError("Target volume must be between 500 ml and 1000 ml");
        return false;
    }

    return writeRegister(Register::TargetVolumeMl, ml);
}

bool DeltaPLC::conveyor(bool run) {
    return writeCoil(Coil::ConveyorRun, run);
}

bool DeltaPLC::setInfeedGate(bool open) {
    return writeCoil(Coil::InfeedGateOpen, open);
}

bool DeltaPLC::setOutfeedGate(bool open) {
    return writeCoil(Coil::OutfeedGateOpen, open);
}

bool DeltaPLC::armUp() {
    if (!writeCoil(Coil::ArmDown, false)) return false;
    return writeCoil(Coil::ArmUp, true);
}

bool DeltaPLC::armDown() {
    if (!writeCoil(Coil::ArmUp, false)) return false;
    return writeCoil(Coil::ArmDown, true);
}

bool DeltaPLC::startFill() {
    return pulseCoil(Coil::FillStart);
}

bool DeltaPLC::stopFill() {
    return pulseCoil(Coil::FillStop);
}

bool DeltaPLC::resetFault() {
    return pulseCoil(Coil::ResetFault);
}

bool DeltaPLC::bottlePresent(bool& present) {
    return readInput(Input::BottlePresent, present);
}

bool DeltaPLC::fillComplete(bool& complete) {
    return readInput(Input::FillComplete, complete);
}

bool DeltaPLC::faultActive(bool& fault) {
    return readInput(Input::FaultActive, fault);
}

bool DeltaPLC::emergencyStopActive(bool& active) {
    return readInput(Input::EmergencyStop, active);
}

bool DeltaPLC::pulseCoil(Coil coil) {
    if (!writeCoil(coil, true)) return false;

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    return writeCoil(coil, false);
}

bool DeltaPLC::writeRawRegister(int address, uint16_t value) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!connected_ || !ctx_) {
        setError("PLC not connected");
        return false;
    }

    if (modbus_write_register(ctx_.get(), address, value) == -1) {
        markDisconnected(modbus_strerror(errno));
        return false;
    }

    return true;
}

bool DeltaPLC::readRawRegister(int address, uint16_t& value) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!connected_ || !ctx_) {
        setError("PLC not connected");
        return false;
    }

    uint16_t tmp = 0;

    if (modbus_read_registers(ctx_.get(), address, 1, &tmp) == -1) {
        markDisconnected(modbus_strerror(errno));
        return false;
    }

    value = tmp;
    return true;
}

bool DeltaPLC::writeRawCoil(int address, bool state) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!connected_ || !ctx_) {
        setError("PLC not connected");
        return false;
    }

    if (modbus_write_bit(ctx_.get(), address, state ? TRUE : FALSE) == -1) {
        markDisconnected(modbus_strerror(errno));
        return false;
    }

    return true;
}

bool DeltaPLC::readRawInput(int address, bool& state) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!connected_ || !ctx_) {
        setError("PLC not connected");
        return false;
    }

    uint8_t bit = 0;

    if (modbus_read_input_bits(ctx_.get(), address, 1, &bit) == -1) {
        markDisconnected(modbus_strerror(errno));
        return false;
    }

    state = bit != 0;
    return true;
}

std::string DeltaPLC::lastError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return lastError_;
}

void DeltaPLC::setError(const std::string& message) {
    lastError_ = message;
}

void DeltaPLC::markDisconnected(const std::string& message) {
    lastError_ = message;
    connected_ = false;
    ctx_.reset();
}
