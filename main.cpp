#include "mbed.h"
#include "bbcar.h"
#include "accelerometer.h"
#include <bitset>
#include "drivers/DigitalOut.h"
#include <events/mbed_events.h>
#include "ble/BLE.h"
#include "gatt_server_process.h"
#include "mbed-trace/mbed_trace.h"

Ticker servo_ticker;
Ticker servo_feedback_ticker;

PwmIn servo0_f(D9), servo1_f(D10);
PwmOut servo0_c(D11), servo1_c(D12);
DigitalInOut pin8(D8);
BBCar car(servo0_c, servo0_f, servo1_c, servo1_f, servo_ticker, servo_feedback_ticker);
BusInOut qti_pin(D4, D5, D6, D7);
static EventQueue event_queue(/* event count */ 10 * EVENTS_EVENT_SIZE);


// Decision flags;
bool r_flag = 0;    // turn right flag
bool l_flag = 0;    // turn left flag
bool c_flag = 0;    // continous -> going straight flag
bool b_flag = 0;    // ready to walk backward flag

// Data from accelerometer
Accelerometer accelerometer;
double rawAccelerationData[3];
double calibratedAccelerationData[3];
bool start_car = false; // use ble to initialize the first start running

class GattServerDemo : ble::GattServer::EventHandler {
    const static uint16_t EXAMPLE_SERVICE_UUID                = 0xA200;
    const static uint16_t ACCELEROMETER_CHARACTERISTIC_UUID_X = 0xA201;
    const static uint16_t ACCELEROMETER_CHARACTERISTIC_UUID_Y = 0xA202;
    const static uint16_t ACCELEROMETER_CHARACTERISTIC_UUID_Z = 0xA203;
    const static uint16_t CONTROL_CHARACTERISTIC_UUID         = 0xA204;

public:
    GattServerDemo() : accelerometer(), start_flag(false) {
        _characteristic_value_x = 0;
        _characteristic_value_y = 0;
        _characteristic_value_z = 0;
        _control_characteristic_value = 0;

        _accelerometer_characteristic_x = new ReadWriteGattCharacteristic<double>(ACCELEROMETER_CHARACTERISTIC_UUID_X, &_characteristic_value_x);
        _accelerometer_characteristic_y = new ReadWriteGattCharacteristic<double>(ACCELEROMETER_CHARACTERISTIC_UUID_Y, &_characteristic_value_y);
        _accelerometer_characteristic_z = new ReadWriteGattCharacteristic<double>(ACCELEROMETER_CHARACTERISTIC_UUID_Z, &_characteristic_value_z);
        _control_characteristic = new WriteOnlyGattCharacteristic<uint8_t>(CONTROL_CHARACTERISTIC_UUID, &_control_characteristic_value);

        if (!_accelerometer_characteristic_x || !_accelerometer_characteristic_y || !_accelerometer_characteristic_z || !_control_characteristic) {
            printf("Allocation of GattCharacteristic failed\r\n");
        }
    }

    ~GattServerDemo() {
        delete _accelerometer_characteristic_x;
        delete _accelerometer_characteristic_y;
        delete _accelerometer_characteristic_z;
        delete _control_characteristic;
    }

    void start(BLE &ble, events::EventQueue &event_queue) {
        GattCharacteristic *charTable[] = {_accelerometer_characteristic_x, _accelerometer_characteristic_y, _accelerometer_characteristic_z, _control_characteristic};
        GattService example_service(EXAMPLE_SERVICE_UUID, charTable, sizeof(charTable) / sizeof(GattCharacteristic *));

        ble.gattServer().addService(example_service);

        ble.gattServer().setEventHandler(this);

        printf("Example service added with UUID 0xA000\r\n");
        printf("Connect and read accelerometer characteristics 0xA201, 0xA202, 0xA203\r\n");
        printf("Write to control characteristic 0xA204 to start/stop BBcar\r\n");

        event_queue.call_every(500, callback(this, &GattServerDemo::updateSensorValue));
    }

private:
    void updateSensorValue() {
        if (start_flag) {
                // Read raw accelerometer data
            double rawAccelerationData[3];
            double calibratedAccelerationData[3];
            accelerometer.GetAcceleromterSensor(rawAccelerationData);
            accelerometer.GetAcceleromterCalibratedData(calibratedAccelerationData);

            _characteristic_value_x = static_cast<double>(calibratedAccelerationData[0]);
            _characteristic_value_y = static_cast<double>(calibratedAccelerationData[1]);
            _characteristic_value_z = static_cast<double>(calibratedAccelerationData[2]);

            BLE::Instance().gattServer().write(_accelerometer_characteristic_x->getValueHandle(), reinterpret_cast<const uint8_t *>(&_characteristic_value_x), sizeof(_characteristic_value_x));
            BLE::Instance().gattServer().write(_accelerometer_characteristic_y->getValueHandle(), reinterpret_cast<const uint8_t *>(&_characteristic_value_y), sizeof(_characteristic_value_y));
            BLE::Instance().gattServer().write(_accelerometer_characteristic_z->getValueHandle(), reinterpret_cast<const uint8_t *>(&_characteristic_value_z), sizeof(_characteristic_value_z));

            // printf("Updated accelerometer data: x=%f, y=%f, z=%f\r\n", _characteristic_value_x, _characteristic_value_y, _characteristic_value_z);
        }
    }

    virtual void onDataWritten(const GattWriteCallbackParams &params) {
        if ((params.handle == _control_characteristic->getValueHandle()) && (params.len == 1)) {
            printf("New control characteristic value written: %x\r\n", *(params.data));
            char command = *(params.data);
            if (command == 's') {
                start_flag = true;
                start_car = true;
            } else if (command == 'p') {
                start_flag = false;
            }
        }
    }

private:
    ReadWriteGattCharacteristic<double> *_accelerometer_characteristic_x = nullptr;
    ReadWriteGattCharacteristic<double> *_accelerometer_characteristic_y = nullptr;
    ReadWriteGattCharacteristic<double> *_accelerometer_characteristic_z = nullptr;
    WriteOnlyGattCharacteristic<uint8_t> *_control_characteristic = nullptr;

    double _characteristic_value_x;
    double _characteristic_value_y;
    double _characteristic_value_z;
    uint8_t _control_characteristic_value;

    bool start_flag;

    Accelerometer accelerometer;
};

void ble_thread_function() {
    BLE &ble = BLE::Instance();
    events::EventQueue event_queue(/* event count */ 10 * EVENTS_EVENT_SIZE);
    GattServerDemo demo;
    GattServerProcess ble_process(event_queue, ble);
    ble_process.on_init(callback(&demo, &GattServerDemo::start));
    ble_process.start();
}

int main() {
    parallax_qti qti1(qti_pin);
    parallax_laserping ping1(pin8);

    mbed_trace_init();

    // Start the BLE thread
    Thread ble_thread;
    ble_thread.start(ble_thread_function);

    int low_speed = 100;
    int mid_speed = 120;
    int high_speed = 150;

    bool laser_lock = false;
    bool stop_flag = 0;
    int pattern;
    // bool stop_laser = false; // stop due to laser ping
    printf("Starting\n");

    while (1) {
        pattern = (int)qti1;
        if (start_car) {
            printf("%d%d%d%d\n", (int)qti_pin[0], (int)qti_pin[1], (int)qti_pin[2], (int)qti_pin[3]);

            // if reach to the laser ping area and already arrived at the place besides the object
            // we should start to move backward until we read the 1111 again
            if (r_flag == 1 && l_flag == 1) {
                r_flag = 0;
                l_flag = 0;
                // cancel each other
            }
            if (ping1 < 8 && (b_flag != 1) && laser_lock == false) {
                b_flag = 1;
            } else {
                if (b_flag == 1 && laser_lock == false) {
                    // if haven't reach 1111 again
                    if (pattern != 0b1111) {
                        // switch (pattern) {
                        //     case 0b1000: car.turn(-90, -0.001); break;
                        //     case 0b1100: car.turn(-80, -0.1); break;
                        //     case 0b0100: car.turn(-70, -0.25); break;
                        //     case 0b0110: car.goStraight(-70); break;
                        //     case 0b0010: car.turn(-70, 0.25); break;
                        //     case 0b0011: car.turn(-80, 0.1); break;
                        //     case 0b0001: car.turn(-90, 0.001); break;
                        // }
                        car.goStraight(-80);
                    } else {
                        car.stop();
                        ThisThread::sleep_for(1000ms);

                        // we now need to turn left
                        car.turn(180, 0.001);
                        ThisThread::sleep_for(500ms);
                        // reset b_flag;
                        b_flag = 0;
                        laser_lock = 1; // now lock the god damn laser ping as we only used this once
                    }
                } else {
                    switch (pattern) {
                        case 0b1000:
                            car.turn(150, -0.001);
                            break; // turn right
                        case 0b1100:
                            car.turn(120, -0.1);
                            break;
                        case 0b0100:
                            car.turn(100, -0.25);
                            break;
                        case 0b0110:
                            car.goStraight(100);
                            break;
                        case 0b0010:
                            car.turn(120, 0.25);
                            break;
                        case 0b0011:
                            car.turn(120, 0.1);
                            break;
                        case 0b0001:
                            car.turn(150, 0.001);
                            break;
                        // marker decision
                        // 0111 -> turn right
                        case 0b0111:
                            r_flag = 1;
                            car.goStraight(100);    // set the flag then continue going
                            // car.turn(150, -0.001);
                            // ThisThread::sleep_for(50ms);
                            break;
                        // 1110 -> turn left
                        case 0b1110:
                            l_flag = 1;
                            car.goStraight(80);
                            // car.turn(150, 0.001);
                            // ThisThread::sleep_for(50ms);
                            break;
                        // 1001 -> continue going straight for the laserping regieon 
                        case 0b1001:
                            c_flag = 1;
                            car.goStraight(80);
                            break;
                        case 0b1111:
                            // turn right
                            if (r_flag == 1 && stop_flag == 0) {
                                car.turn(150, -0.001);
                                ThisThread::sleep_for(100ms);
                                // reset corresponding flag
                                r_flag = 0;
                                break;
                            } else if (l_flag == 1 && stop_flag == 0) {
                                car.turn(150, 0.001);
                                ThisThread::sleep_for(100ms);
                                // reset corresponding flag
                                l_flag = 0;
                                break;
                            } else if (c_flag == 1 && stop_flag == 0) {
                                car.goStraight(80);
                                // reset corresponding flag
                                c_flag = 0;
                                break;
                            } else if (c_flag == 0 && stop_flag == 0) {
                                // this means that we've reached the destination
                                // pause for a while
                                car.stop();
                                ThisThread::sleep_for(500ms);

                                while(1) {
                                    car.goStraight(100);
                                    ThisThread::sleep_for(5ms);
                                    pattern = (int)qti1;
                                    if(pattern != 0b1111) {
                                        continue;
                                    } else {
                                        stop_flag = 1;
                                        break;
                                    }
                                }
                            } else if (stop_flag == 1) {
                                car.stop();
                            }
                        case 0b0000:
                            continue;
                        default:
                            car.stop();
                    }
                }

            }
            // ThisThread::sleep_for(10ms);
            ThisThread::sleep_for(5ms);
        }
    }
}
