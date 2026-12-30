/*
Copyright (c) 2021-2026 zctxcode
Author: zctxcode
Repository: https://github.com/zctxcode/zctx-board-v4
*/

//% color="#ECA40D" weight=20 icon="\uf085" block="zctxcode"
namespace zctxcode {

    const PCA9685_ADD = 0x40
    const MODE1 = 0x00
    const MODE2 = 0x01
    const SUBADR1 = 0x02
    const SUBADR2 = 0x03
    const SUBADR3 = 0x04

    const LED0_ON_L = 0x06
    const LED0_ON_H = 0x07
    const LED0_OFF_L = 0x08
    const LED0_OFF_H = 0x09

    const ALL_LED_ON_L = 0xFA
    const ALL_LED_ON_H = 0xFB
    const ALL_LED_OFF_L = 0xFC
    const ALL_LED_OFF_H = 0xFD

    const PRESCALE = 0xFE

    // 50Hz 硬件四相错峰方波参数（与原驱动转向与速度完全一致，200步/秒）
    const STP_CHA_L = 2047
    const STP_CHA_H = 4095

    const STP_CHB_L = 1
    const STP_CHB_H = 2047

    const STP_CHC_L = 1023
    const STP_CHC_H = 3071

    const STP_CHD_L = 3071
    const STP_CHD_H = 1023

    // prescale=121 时理论频率为 25MHz/(4096*122)=50.0288Hz（周期 19.9885ms）：
    // 24BYJ-48（1:64 标准齿比）：512 周期 / 50.0288Hz = 10,234,105 us
    // 28BYJ-48（实测 63.68395:1 齿比）：509.4716 周期 / 50.0288Hz = 10,183,566 us
    const STP_REV_US_24BYJ48 = 10234105
    const STP_REV_US_28BYJ48 = 10183566

    let initialized = false
    let stepperCal24 = 100
    let stepperCal28 = 100
    let stepperBurstBuf = pins.createBuffer(17)

    export enum enStepperType {
        //% blockId="S24BYJ48" block="24BYJ-48"
        S24BYJ48 = 1,
        //% blockId="S28BYJ48" block="28BYJ-48"
        S28BYJ48 = 2
    }

    export enum enSteppers {
        B1 = 0x1,
        B2 = 0x2
    }

    export enum enPos {
        //% blockId="forward" block="forward"
        forward = 1,
        //% blockId="reverse" block="reverse"
        reverse = 2,
        //% blockId="stop" block="stop"
        stop = 3
    }

    export enum enTurns {
        //% blockId="T1B4" block="1/4"
        T1B4 = 90,
        //% blockId="T1B2" block="1/2"
        T1B2 = 180,
        //% blockId="T1B0" block="1"
        T1B0 = 360,
        //% blockId="T2B0" block="2"
        T2B0 = 720,
        //% blockId="T3B0" block="3"
        T3B0 = 1080,
        //% blockId="T4B0" block="4"
        T4B0 = 1440,
        //% blockId="T5B0" block="5"
        T5B0 = 1800
    }

    export enum enServo {
        S1 = 0,
        S2,
        S3,
        S4,
        S5,
        S6,
        S7,
        S8
    }

    export enum enMotors {
        M1 = 8,
        M2 = 10,
        M3 = 12,
        M4 = 14
    }

    function i2cwrite(addr: number, reg: number, value: number) {
        let buf = pins.createBuffer(2)
        buf[0] = reg
        buf[1] = value
        pins.i2cWriteBuffer(addr, buf)
    }

    function i2ccmd(addr: number, value: number) {
        let buf = pins.createBuffer(1)
        buf[0] = value
        pins.i2cWriteBuffer(addr, buf)
    }

    function i2cread(addr: number, reg: number) {
        pins.i2cWriteNumber(addr, reg, NumberFormat.UInt8BE);
        let val = pins.i2cReadNumber(addr, NumberFormat.UInt8BE);
        return val;
    }

    function initPCA9685(): void {
        i2cwrite(PCA9685_ADD, MODE1, 0x00)
        setFreq(50);
        initialized = true
    }

    function setFreq(freq: number): void {
        let prescaleval = 25000000;
        prescaleval /= 4096;
        prescaleval /= freq;
        prescaleval -= 1;
        let prescale = Math.round(prescaleval);
        let oldmode = i2cread(PCA9685_ADD, MODE1);
        let newmode = (oldmode & 0x7F) | 0x10; // sleep
        i2cwrite(PCA9685_ADD, MODE1, newmode); // go to sleep
        i2cwrite(PCA9685_ADD, PRESCALE, prescale); // set the prescaler
        i2cwrite(PCA9685_ADD, MODE1, oldmode);
        control.waitMicros(5000);
        i2cwrite(PCA9685_ADD, MODE1, oldmode | 0xa1);
    }

    function setPwm(channel: number, on: number, off: number): void {
        if (channel < 0 || channel > 15)
            return;
        if (!initialized) {
            initPCA9685();
        }
        let buf = pins.createBuffer(5);
        buf[0] = LED0_ON_L + 4 * channel;
        buf[1] = on & 0xff;
        buf[2] = (on >> 8) & 0xff;
        buf[3] = off & 0xff;
        buf[4] = (off >> 8) & 0xff;
        pins.i2cWriteBuffer(PCA9685_ADD, buf);
    }

    function writeChInBurst(slot: number, on: number, off: number): void {
        let pos = 1 + slot * 4;
        stepperBurstBuf[pos] = on & 0xff;
        stepperBurstBuf[pos + 1] = (on >> 8) & 0xff;
        stepperBurstBuf[pos + 2] = off & 0xff;
        stepperBurstBuf[pos + 3] = (off >> 8) & 0xff;
    }

    /**
     * 单次 17 字节 I2C 原子写入 4 路 PWM 相位寄存器，消除 4 路逐个写入的启动时差。
     * B1 对应 ch8..ch11，B2 对应 ch12..ch15，相序与原驱动完全一致。
     */
    function setStepper(index: number, dir: boolean): void {
        if (index == enSteppers.B1) {
            stepperBurstBuf[0] = LED0_ON_L + 4 * 8;
            if (dir) {
                // ch8=D, ch9=B, ch10=C, ch11=A
                writeChInBurst(0, STP_CHD_L, STP_CHD_H);
                writeChInBurst(1, STP_CHB_L, STP_CHB_H);
                writeChInBurst(2, STP_CHC_L, STP_CHC_H);
                writeChInBurst(3, STP_CHA_L, STP_CHA_H);
            } else {
                // ch8=A, ch9=C, ch10=B, ch11=D
                writeChInBurst(0, STP_CHA_L, STP_CHA_H);
                writeChInBurst(1, STP_CHC_L, STP_CHC_H);
                writeChInBurst(2, STP_CHB_L, STP_CHB_H);
                writeChInBurst(3, STP_CHD_L, STP_CHD_H);
            }
        } else {
            stepperBurstBuf[0] = LED0_ON_L + 4 * 12;
            if (dir) {
                // ch12=A, ch13=C, ch14=B, ch15=D
                writeChInBurst(0, STP_CHA_L, STP_CHA_H);
                writeChInBurst(1, STP_CHC_L, STP_CHC_H);
                writeChInBurst(2, STP_CHB_L, STP_CHB_H);
                writeChInBurst(3, STP_CHD_L, STP_CHD_H);
            } else {
                // ch12=D, ch13=B, ch14=C, ch15=A
                writeChInBurst(0, STP_CHD_L, STP_CHD_H);
                writeChInBurst(1, STP_CHB_L, STP_CHB_H);
                writeChInBurst(2, STP_CHC_L, STP_CHC_H);
                writeChInBurst(3, STP_CHA_L, STP_CHA_H);
            }
        }
        pins.i2cWriteBuffer(PCA9685_ADD, stepperBurstBuf);
    }

    /**
     * 单次 17 字节 I2C 原子关断对应步进电机的 4 路线圈（FULL OFF），避免断电不同步与误停另一路电机。
     */
    function stopStepper(index: enSteppers): void {
        stepperBurstBuf[0] = LED0_ON_L + 4 * (index == enSteppers.B1 ? 8 : 12);
        for (let i = 0; i < 4; i++) {
            writeChInBurst(i, 0, 0x1000);
        }
        pins.i2cWriteBuffer(PCA9685_ADD, stepperBurstBuf);
    }

    function getStepperRevUs(model: enStepperType): number {
        if (model == enStepperType.S24BYJ48) {
            return STP_REV_US_24BYJ48 * stepperCal24 / 100;
        }
        return STP_REV_US_28BYJ48 * stepperCal28 / 100;
    }

    /**
     * 微秒级高精度延时：主体使用 basic.pause 保持系统响应，尾部用 waitMicros 精准收尾，
     * 彻底消除 basic.pause 的 6ms 调度节拍量化误差。
     */
    function waitUntilMicros(targetUs: number): void {
        while (true) {
            let rem = targetUs - input.runningTimeMicros();
            if (rem <= 0) {
                break;
            }
            if (rem > 14000) {
                basic.pause(Math.idiv(rem - 10000, 1000));
            } else {
                control.waitMicros(rem);
                break;
            }
        }
    }

    function stopMotor(index: number) {
        setPwm(index, 0, 0);
        setPwm(index + 1, 0, 0);
    }

    //% blockId=zctxcode_Servo block="Servo(180°)|num %num|value %value"
    //% weight=97
    //% blockGap=10
    //% num.min=1 num.max=4 value.min=0 value.max=180
    //% name.fieldEditor="gridpicker" name.fieldOptions.columns=20
    export function Servo(num: enServo, value: number): void {
        // 50hz: 20,000 us
        let us = (value * 1800 / 180 + 600); // 0.6 ~ 2.4
        let pwm = us * 4096 / 20000;
        setPwm(num, 0, pwm);
    }

    //% blockId=zctxcode_Servo2 block="Servo(270°)|num %num|value %value"
    //% weight=96
    //% blockGap=10
    //% num.min=1 num.max=4 value.min=0 value.max=270
    //% name.fieldEditor="gridpicker" name.fieldOptions.columns=20
    export function Servo2(num: enServo, value: number): void {
        // 50hz: 20,000 us
        let newvalue = Math.map(value, 0, 270, 0, 180);
        let us = (newvalue * 1800 / 180 + 600); // 0.6 ~ 2.4
        let pwm = us * 4096 / 20000;
        setPwm(num, 0, pwm);
    }

    //% blockId=zctxcode_Servo3 block="Servo(360°)|num %num|pos %pos|value %value"
    //% weight=96
    //% blockGap=10
    //% num.min=1 num.max=4 value.min=0 value.max=90
    //% name.fieldEditor="gridpicker" name.fieldOptions.columns=20
    export function Servo3(num: enServo, pos: enPos, value: number): void {
        // 50hz: 20,000 us
        if (pos == enPos.stop) {
            let us = (86 * 1800 / 180 + 600);
            let pwm = us * 4096 / 20000;
            setPwm(num, 0, pwm);
        } else if (pos == enPos.forward) {
            let us = ((90 - value) * 1800 / 180 + 600);
            let pwm = us * 4096 / 20000;
            setPwm(num, 0, pwm);
        } else if (pos == enPos.reverse) {
            let us = ((90 + value) * 1800 / 180 + 600);
            let pwm = us * 4096 / 20000;
            setPwm(num, 0, pwm);
        }
    }

    //% blockId=zctxcode_MotorRun block="Motor|%index|speed(-255~255) %speed"
    //% weight=93
    //% speed.min=-255 speed.max=255
    //% name.fieldEditor="gridpicker" name.fieldOptions.columns=4
    export function MotorRun(index: enMotors, speed: number): void {
        if (!initialized) {
            initPCA9685()
        }
        speed = speed * 16; // map 255 to 4096
        if (speed >= 4096) {
            speed = 4095
        }
        if (speed <= -4096) {
            speed = -4095
        }

        let a = index
        let b = index + 1

        if (a > 10) {
            if (speed >= 0) {
                setPwm(a, 0, speed)
                setPwm(b, 0, 0)
            } else {
                setPwm(a, 0, 0)
                setPwm(b, 0, -speed)
            }
        } else {
            if (speed >= 0) {
                setPwm(b, 0, speed)
                setPwm(a, 0, 0)
            } else {
                setPwm(b, 0, 0)
                setPwm(a, 0, -speed)
            }
        }
    }

    //% blockId=zctxcode_MotorRunDual block="Motor|%motor1|speed %speed1|%motor2|speed %speed2"
    //% weight=92
    //% blockGap=50
    //% speed1.min=-255 speed1.max=255
    //% speed2.min=-255 speed2.max=255
    //% name.fieldEditor="gridpicker" name.fieldOptions.columns=2
    export function MotorRunDual(motor1: enMotors, speed1: number, motor2: enMotors, speed2: number): void {
        MotorRun(motor1, speed1);
        MotorRun(motor2, speed2);
    }

    //% blockId=zctxcode_MotorStopAll block="Motor Stop All"
    //% weight=91
    //% blockGap=50
    export function MotorStopAll(): void {
        if (!initialized) {
            initPCA9685()
        }

        stopMotor(enMotors.M1);
        stopMotor(enMotors.M2);
        stopMotor(enMotors.M3);
        stopMotor(enMotors.M4);
    }

    //% blockId=zctxcode_StepperModelDegree block="Stepper Motor|%model|%index|degree %degree"
    //% weight=90
    export function StepperDegree(model: enStepperType, index: enSteppers, degree: number): void {
        if (!initialized) {
            initPCA9685();
        }
        if (degree == 0) {
            stopStepper(index);
            return;
        }
        let durationUs = Math.round(getStepperRevUs(model) * Math.abs(degree) / 360);
        setStepper(index, degree > 0);
        let targetUs = input.runningTimeMicros() + durationUs;
        waitUntilMicros(targetUs);
        stopStepper(index);
    }

    //% blockId=zctxcode_StepperModelTurn block="Stepper Motor|%model|%index|turn %turn|circle"
    //% weight=89
    export function StepperTurn(model: enStepperType, index: enSteppers, turn: enTurns): void {
        let degree = turn;
        StepperDegree(model, index, degree);
    }

    //% blockId=zctxcode_StepperModelDual block="Dual Stepper Motor|%model|B1 %degree1|B2 %degree2"
    //% weight=88
    export function StepperDual(model: enStepperType, degree1: number, degree2: number): void {
        if (!initialized) {
            initPCA9685();
        }
        let revUs = getStepperRevUs(model);
        let dur1 = Math.round(revUs * Math.abs(degree1) / 360);
        let dur2 = Math.round(revUs * Math.abs(degree2) / 360);

        if (dur1 == 0 && dur2 == 0) {
            stopStepper(enSteppers.B1);
            stopStepper(enSteppers.B2);
            return;
        }
        if (dur1 > 0) {
            setStepper(enSteppers.B1, degree1 > 0);
        } else {
            stopStepper(enSteppers.B1);
        }
        if (dur2 > 0) {
            setStepper(enSteppers.B2, degree2 > 0);
        } else {
            stopStepper(enSteppers.B2);
        }

        let startUs = input.runningTimeMicros();
        if (dur1 == 0) {
            waitUntilMicros(startUs + dur2);
            stopStepper(enSteppers.B2);
        } else if (dur2 == 0) {
            waitUntilMicros(startUs + dur1);
            stopStepper(enSteppers.B1);
        } else if (dur1 < dur2) {
            waitUntilMicros(startUs + dur1);
            stopStepper(enSteppers.B1);
            waitUntilMicros(startUs + dur2);
            stopStepper(enSteppers.B2);
        } else if (dur2 < dur1) {
            waitUntilMicros(startUs + dur2);
            stopStepper(enSteppers.B2);
            waitUntilMicros(startUs + dur1);
            stopStepper(enSteppers.B1);
        } else {
            waitUntilMicros(startUs + dur1);
            stopStepper(enSteppers.B1);
            stopStepper(enSteppers.B2);
        }
    }

    /**
     * 校准步进电机角度比例（默认 100%，如实测转多了 5% 可设为 95%，转少了 5% 可设为 105%）
     */
    //% blockId=zctxcode_StepperCalibrate block="Stepper Calibrate|%model|scale %percent|\%"
    //% weight=87
    //% percent.min=20 percent.max=200 percent.defl=100
    export function StepperCalibrate(model: enStepperType, percent: number): void {
        if (percent < 20) {
            percent = 20;
        } else if (percent > 200) {
            percent = 200;
        }
        if (model == enStepperType.S24BYJ48) {
            stepperCal24 = percent;
        } else {
            stepperCal28 = percent;
        }
    }

    //% blockId=zctxcode_PWMOFF block="PWM OFF|%index"
    //% weight=86
    export function PWMOFF(index: number): void {
        setPwm(index, 0, 0);
    }

}
