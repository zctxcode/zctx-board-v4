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

    // 4 拍双相励磁整步序列（与原 PCA9685 50Hz 四相波转向 100% 一致）
    // bit0~bit3 依次对应 B1(ch8..ch11) 或 B2(ch12..ch15)
    const STEP_SEQ = [0x03, 0x06, 0x0C, 0x09]

    // 每转 360° 整步数（4 拍双相励磁）：
    // 28BYJ-48 实测齿比 63.68395:1 -> 32 * 63.68395 = 2037.89 ≈ 2038 步/圈
    // 24BYJ-48 默认 1:64 标准齿比 -> 2048 步/圈（若实测为 1:16 改为 512，1:32 改为 1024）
    const STP_STEPS_24BYJ48 = 2048
    const STP_STEPS_28BYJ48 = 2038

    // 单步附加微秒延时（17 字节 I2C 传输约 1.5ms，加 3300us 约 4.8ms/步 ≈ 208步/秒，平稳防丢步）
    const STP_STEP_DELAY_US = 3300
    const STP_DUAL_DELAY_US = 1800

    let initialized = false
    let stepperPhaseB1 = 0
    let stepperPhaseB2 = 0
    let stepperRemB1 = 0
    let stepperRemB2 = 0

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

    function getStepperStepsPerRev(model: enStepperType): number {
        if (model == enStepperType.S24BYJ48) {
            return STP_STEPS_24BYJ48;
        }
        return STP_STEPS_28BYJ48;
    }

    /**
     * 通过 PCA9685 FULL-ON / FULL-OFF 在单次 17 字节 I2C 传输中原子切换 4 相线圈，
     * 彻底消除 PCA9685 内部 RC 晶振频偏与 basic.pause 计时误差。
     */
    function writeStepperCoils(baseCh: number, mask: number): void {
        let buf = pins.createBuffer(17);
        buf[0] = LED0_ON_L + 4 * baseCh;
        for (let i = 0; i < 4; i++) {
            let off = 1 + i * 4;
            if ((mask & (1 << i)) != 0) {
                buf[off] = 0x00;
                buf[off + 1] = 0x10; // FULL ON
                buf[off + 2] = 0x00;
                buf[off + 3] = 0x00;
            } else {
                buf[off] = 0x00;
                buf[off + 1] = 0x00;
                buf[off + 2] = 0x00;
                buf[off + 3] = 0x10; // FULL OFF
            }
        }
        pins.i2cWriteBuffer(PCA9685_ADD, buf);
    }

    function stopStepper(index: enSteppers): void {
        let baseCh = index == enSteppers.B1 ? 8 : 12;
        writeStepperCoils(baseCh, 0);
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
        let isB1 = (index == enSteppers.B1);
        let baseCh = isB1 ? 8 : 12;
        let stepsPerRev = getStepperStepsPerRev(model);

        // 累加亚步小数余量，消除小角度循环时的累计舍入误差
        let exactSteps = degree * stepsPerRev / 360;
        let totalSteps = exactSteps + (isB1 ? stepperRemB1 : stepperRemB2);
        let steps = Math.round(totalSteps);
        if (isB1) {
            stepperRemB1 = totalSteps - steps;
        } else {
            stepperRemB2 = totalSteps - steps;
        }

        if (steps == 0) {
            stopStepper(index);
            return;
        }

        let dir = steps > 0;
        let count = Math.abs(steps);
        // B1 正转相位 +1、反转 -1(即 +3 mod 4)；B2 相反，与原驱动转向完全一致
        let delta = isB1 ? (dir ? 1 : 3) : (dir ? 3 : 1);
        let phase = isB1 ? stepperPhaseB1 : stepperPhaseB2;

        // 轻锁当前相位 4ms，避免停机再启动时跳步
        writeStepperCoils(baseCh, STEP_SEQ[phase]);
        control.waitMicros(4000);

        for (let i = 0; i < count; i++) {
            phase = (phase + delta) & 3;
            writeStepperCoils(baseCh, STEP_SEQ[phase]);
            // 前 4 步软启动延时，防止惯性丢步
            let delayUs = i < 4 ? (STP_STEP_DELAY_US + 2000) : STP_STEP_DELAY_US;
            control.waitMicros(delayUs);
            if ((i & 15) == 15) {
                basic.pause(0);
            }
        }

        if (isB1) {
            stepperPhaseB1 = phase;
        } else {
            stepperPhaseB2 = phase;
        }

        // 末端保持 15ms 稳定到位后再断电，防止惯性过冲
        basic.pause(15);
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
        let stepsPerRev = getStepperStepsPerRev(model);

        let exact1 = degree1 * stepsPerRev / 360 + stepperRemB1;
        let steps1 = Math.round(exact1);
        stepperRemB1 = exact1 - steps1;

        let exact2 = degree2 * stepsPerRev / 360 + stepperRemB2;
        let steps2 = Math.round(exact2);
        stepperRemB2 = exact2 - steps2;

        let abs1 = Math.abs(steps1);
        let abs2 = Math.abs(steps2);
        let maxSteps = Math.max(abs1, abs2);

        if (maxSteps == 0) {
            stopStepper(enSteppers.B1);
            stopStepper(enSteppers.B2);
            return;
        }

        let delta1 = steps1 > 0 ? 1 : 3;
        let delta2 = steps2 > 0 ? 3 : 1;

        if (abs1 > 0) {
            writeStepperCoils(8, STEP_SEQ[stepperPhaseB1]);
        } else {
            stopStepper(enSteppers.B1);
        }
        if (abs2 > 0) {
            writeStepperCoils(12, STEP_SEQ[stepperPhaseB2]);
        } else {
            stopStepper(enSteppers.B2);
        }
        control.waitMicros(4000);

        for (let i = 0; i < maxSteps; i++) {
            let active = 0;
            if (i < abs1) {
                stepperPhaseB1 = (stepperPhaseB1 + delta1) & 3;
                writeStepperCoils(8, STEP_SEQ[stepperPhaseB1]);
                active++;
            } else if (i == abs1 && abs1 > 0) {
                stopStepper(enSteppers.B1);
            }

            if (i < abs2) {
                stepperPhaseB2 = (stepperPhaseB2 + delta2) & 3;
                writeStepperCoils(12, STEP_SEQ[stepperPhaseB2]);
                active++;
            } else if (i == abs2 && abs2 > 0) {
                stopStepper(enSteppers.B2);
            }

            let baseDelay = active == 2 ? STP_DUAL_DELAY_US : STP_STEP_DELAY_US;
            let delayUs = i < 4 ? (baseDelay + 2000) : baseDelay;
            control.waitMicros(delayUs);
            if ((i & 15) == 15) {
                basic.pause(0);
            }
        }

        basic.pause(15);
        stopStepper(enSteppers.B1);
        stopStepper(enSteppers.B2);
    }

    //% blockId=zctxcode_PWMOFF block="PWM OFF|%index"
    //% weight=87
    export function PWMOFF(index: number): void {
        setPwm(index, 0, 0);
    }

}
