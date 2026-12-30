/*
Copyright (c) 2021-2026 zctxcode
Author: zctxcode
Repository: https://github.com/zctxcode/zctx-board-v4

Hardware audit notes (original register/channel mapping preserved until real-board check):
1. enMotors uses M1=14, M2=16, M3=18, M4=20, while setPwm ignores channel < 0 or > 15 (M2/M3/M4 skipped).
2. setPwm writes 8-bit duty cycle to 0x02+channel and ignores `on`;
   setStepper writes static duty cycles (STP_CH*_H), which may need 4-step/8-step software stepping on pure PCA9635.
3. enServo S3..S8 (channels 2..7) overlap with stepper B1 (2..5) and B2 (6..9).
4. setFreq writes PRESCALE=0xFE with value 254 while Servo math assumes 50Hz (20,000 us).
5. Stepper timing 10240 * degree / 360 should be calibrated on real 24BYJ-48 hardware if rotation angle differs.
*/

//% color="#ECA40D" weight=30 icon="\uf135" block="zctxcode"
namespace zctxcode {

    const PCA9635_ADD = 0x70
    const MODE1 = 0x00
    const PRESCALE = 0xFE

    const STP_CHA_H = 255
    const STP_CHB_H = 128
    const STP_CHC_H = 191
    const STP_CHD_H = 127

    let initialized = false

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

    /**
     * 直流电机选择枚举
     */
    export enum enMotors {
        M1 = 14,
        M2 = 16,
        M3 = 18,
        M4 = 20
    }

    /**
     * 向指定的 I2C 地址和寄存器写入一个字节的数据
     * @param addr I2C 设备地址
     * @param reg 寄存器地址
     * @param value 要写入的字节数据
     */
    function i2cwrite(addr: number, reg: number, value: number): void {
        let buf = pins.createBuffer(2)
        buf[0] = reg
        buf[1] = value
        pins.i2cWriteBuffer(addr, buf)
    }

    /**
     * 从指定的 I2C 地址和寄存器读取一个字节的数据
     * @param addr I2C 设备地址
     * @param reg 寄存器地址
     * @returns 读取到的字节数据
     */
    function i2cread(addr: number, reg: number): number {
        pins.i2cWriteNumber(addr, reg, NumberFormat.UInt8BE);
        let val = pins.i2cReadNumber(addr, NumberFormat.UInt8BE);
        return val;
    }

    /**
     * 初始化驱动芯片
     */
    function initPCA9635(): void {
        i2cwrite(PCA9635_ADD, MODE1, 0x00);
        setFreq(24);
        initialized = true;
    }

    /**
     * 设置 PWM 频率预分频值
     * @param freq PWM 频率 (Hz)
     */
    function setFreq(freq: number): void {
        let prescale = 254;
        let oldmode = i2cread(PCA9635_ADD, MODE1);
        let newmode = (oldmode & 0x7F) | 0x10;
        i2cwrite(PCA9635_ADD, MODE1, newmode);
        i2cwrite(PCA9635_ADD, PRESCALE, prescale);
        i2cwrite(PCA9635_ADD, MODE1, oldmode);
        control.waitMicros(5000);
        i2cwrite(PCA9635_ADD, MODE1, oldmode | 0xa1);
    }

    /**
     * 设置指定通道的 PWM 输出
     * @param channel PWM 通道 (0-15)
     * @param on PWM 开启计数值
     * @param off PWM 占空比计数值 (0-255)
     */
    function setPwm(channel: number, on: number, off: number): void {
        if (channel < 0 || channel > 15)
            return;
        if (!initialized) {
            initPCA9635();
        }
        let buf = pins.createBuffer(2);
        buf[0] = 0x02 + channel;
        buf[1] = off & 0xff;
        pins.i2cWriteBuffer(PCA9635_ADD, buf);
    }

    /**
     * 控制 24BYJ-48 步进电机输出通道
     * @param index 选择步进电机 (B1: 通道 2~5, B2: 通道 6~9)
     * @param dir 旋转方向 (true: 正转, false: 反转)
     */
    function setStepper(index: number, dir: boolean): void {
        if (index == enSteppers.B1) {
            if (dir) {
                setPwm(5, 0, STP_CHA_H);
                setPwm(3, 0, STP_CHB_H);
                setPwm(4, 0, STP_CHC_H);
                setPwm(2, 0, STP_CHD_H);
            } else {
                setPwm(2, 0, STP_CHA_H);
                setPwm(4, 0, STP_CHB_H);
                setPwm(3, 0, STP_CHC_H);
                setPwm(5, 0, STP_CHD_H);
            }
        } else {
            if (dir) {
                setPwm(6, 0, STP_CHA_H);
                setPwm(8, 0, STP_CHB_H);
                setPwm(7, 0, STP_CHC_H);
                setPwm(9, 0, STP_CHD_H);
            } else {
                setPwm(9, 0, STP_CHA_H);
                setPwm(7, 0, STP_CHB_H);
                setPwm(8, 0, STP_CHC_H);
                setPwm(6, 0, STP_CHD_H);
            }
        }
    }

    /**
     * 停止指定步进电机对应的 PWM 通道
     * @param index 选择要停止的步进电机 (B1 或 B2)
     */
    function stopStepper(index: enSteppers): void {
        if (index == enSteppers.B1) {
            setPwm(2, 0, 0);
            setPwm(3, 0, 0);
            setPwm(4, 0, 0);
            setPwm(5, 0, 0);
        } else {
            setPwm(6, 0, 0);
            setPwm(7, 0, 0);
            setPwm(8, 0, 0);
            setPwm(9, 0, 0);
        }
    }

    /**
     * 停止指定的直流电机
     * @param index 电机通道
     */
    function stopMotor(index: number): void {
        setPwm(index, 0, 0);
        setPwm(index + 1, 0, 0);
    }

    //% blockId=zctxcode_Servo block="Servo(180°)|num %num|value %value"
    //% weight=97
    //% blockGap=10
    //% value.min=0 value.max=180
    export function Servo(num: enServo, value: number): void {
        // 50hz: 20,000 us
        let us = (value * 1800 / 180 + 600);
        let pwm = us * 256 / 20000;
        setPwm(num, 0, pwm);
    }

    //% blockId=zctxcode_Servo3 block="Servo(360°)|num %num|pos %pos|value %value"
    //% weight=96
    //% blockGap=10
    //% value.min=0 value.max=90
    export function Servo3(num: enServo, pos: enPos, value: number): void {
        // 50hz: 20,000 us
        if (pos == enPos.stop) {
            let us = (86 * 1800 / 180 + 600);
            let pwm = us * 256 / 20000;
            setPwm(num, 0, pwm);
        } else if (pos == enPos.forward) {
            let us = ((90 - value) * 1800 / 180 + 600);
            let pwm = us * 256 / 20000;
            setPwm(num, 0, pwm);
        } else if (pos == enPos.reverse) {
            let us = ((90 + value) * 1800 / 180 + 600);
            let pwm = us * 256 / 20000;
            setPwm(num, 0, pwm);
        }
    }

    //% blockId=zctxcode_Servo4 block="Servo(360°_rotatable)|num %num|pos %pos|value %value"
    //% weight=95
    //% blockGap=10
    //% value.min=0 value.max=90
    export function Servo4(num: enServo, pos: enPos, value: number): void {
        // 50hz: 20,000 us
        if (pos == enPos.stop) {
            let us = (110 * 1800 / 180 + 600);
            let pwm = us * 256 / 20000;
            setPwm(num, 0, pwm);
        } else if (pos == enPos.forward) {
            let us = ((110 - value) * 1800 / 180 + 600);
            let pwm = us * 256 / 20000;
            setPwm(num, 0, pwm);
        } else if (pos == enPos.reverse) {
            let us = ((110 + value) * 1800 / 180 + 600);
            let pwm = us * 256 / 20000;
            setPwm(num, 0, pwm);
        }
    }

    //% blockId=zctxcode_Servo2 block="Servo(270°)|num %num|value %value"
    //% weight=94
    //% blockGap=10
    //% value.min=0 value.max=270
    export function Servo2(num: enServo, value: number): void {
        // 50hz: 20,000 us
        let newvalue = Math.map(value, 0, 270, 0, 180);
        let us = (newvalue * 1800 / 180 + 600);
        let pwm = us * 256 / 20000;
        setPwm(num, 0, pwm);
    }

    //% blockId=zctxcode_MotorRun block="Motor|%index|speed(-255~255) %speed"
    //% weight=93
    //% blockGap=10
    //% speed.min=-255 speed.max=255
    export function MotorRun(index: enMotors, speed: number): void {
        if (!initialized) {
            initPCA9635();
        }
        if (speed >= 256) {
            speed = 255;
        }
        if (speed <= -256) {
            speed = -255;
        }

        let a = index;
        let b = index + 1;

        if (speed >= 0) {
            setPwm(a, 0, speed);
            setPwm(b, 0, 0);
        } else {
            setPwm(a, 0, 0);
            setPwm(b, 0, -speed);
        }
    }

    //% blockId=zctxcode_MotorRunDual block="Motor|%motor1|speed %speed1|%motor2|speed %speed2"
    //% weight=92
    //% blockGap=50
    //% speed1.min=-255 speed1.max=255
    //% speed2.min=-255 speed2.max=255
    export function MotorRunDual(motor1: enMotors, speed1: number, motor2: enMotors, speed2: number): void {
        MotorRun(motor1, speed1);
        MotorRun(motor2, speed2);
    }

    //% blockId=zctxcode_MotorStopAll block="Motor Stop All"
    //% weight=91
    //% blockGap=50
    export function MotorStopAll(): void {
        if (!initialized) {
            initPCA9635();
        }
        stopMotor(enMotors.M1);
        stopMotor(enMotors.M2);
        stopMotor(enMotors.M3);
        stopMotor(enMotors.M4);
    }

    /**
     * 控制 24BYJ-48 步进电机旋转指定角度（正数正转，负数反转）
     * @param index 选择步进电机 (B1 或 B2)
     * @param degree 旋转角度，例如 90 或 -90
     */
    //% blockId=zctxcode_Stepper24Degree block="Stepper 24BYJ-48|%index|degree %degree"
    //% weight=90
    //% blockGap=10
    export function StepperDegree(index: enSteppers, degree: number): void {
        if (!initialized) {
            initPCA9635();
        }
        if (degree == 0) {
            stopStepper(index);
            return;
        }
        setStepper(index, degree > 0);
        degree = Math.abs(degree);
        basic.pause(10240 * degree / 360);
        stopStepper(index);
    }

    /**
     * 控制 24BYJ-48 步进电机旋转指定圈数
     * @param index 选择步进电机 (B1 或 B2)
     * @param turn 旋转圈数
     */
    //% blockId=zctxcode_Stepper24Turn block="Stepper 24BYJ-48|%index|turn %turn|circle"
    //% weight=89
    //% blockGap=10
    export function StepperTurn(index: enSteppers, turn: enTurns): void {
        StepperDegree(index, turn);
    }

    /**
     * 同时控制双步进电机 B1 和 B2 旋转指定角度
     * @param degree1 B1 步进电机旋转角度
     * @param degree2 B2 步进电机旋转角度
     */
    //% blockId=zctxcode_StepperDual block="Dual Stepper(Degree) |B1 %degree1| B2 %degree2"
    //% weight=88
    //% blockGap=30
    export function StepperDual(degree1: number, degree2: number): void {
        if (!initialized) {
            initPCA9635();
        }
        if (degree1 == 0 && degree2 == 0) {
            stopStepper(enSteppers.B1);
            stopStepper(enSteppers.B2);
            return;
        }
        if (degree1 != 0) {
            setStepper(enSteppers.B1, degree1 > 0);
        } else {
            stopStepper(enSteppers.B1);
        }
        if (degree2 != 0) {
            setStepper(enSteppers.B2, degree2 > 0);
        } else {
            stopStepper(enSteppers.B2);
        }
        degree1 = Math.abs(degree1);
        degree2 = Math.abs(degree2);
        if (degree1 == 0) {
            basic.pause(10240 * degree2 / 360);
            stopStepper(enSteppers.B2);
        } else if (degree2 == 0) {
            basic.pause(10240 * degree1 / 360);
            stopStepper(enSteppers.B1);
        } else if (degree1 < degree2) {
            let time = 10240 * degree1 / 360;
            basic.pause(time);
            stopStepper(enSteppers.B1);
            let time2 = 10240 * (degree2 - degree1) / 360;
            basic.pause(time2);
            stopStepper(enSteppers.B2);
        } else if (degree2 < degree1) {
            let time = 10240 * degree2 / 360;
            basic.pause(time);
            stopStepper(enSteppers.B2);
            let time2 = 10240 * (degree1 - degree2) / 360;
            basic.pause(time2);
            stopStepper(enSteppers.B1);
        } else {
            let time = 10240 * degree1 / 360;
            basic.pause(time);
            stopStepper(enSteppers.B1);
            stopStepper(enSteppers.B2);
        }
    }

    /**
     * 关闭指定通道的 PWM 输出 (0-15)
     * @param index PWM 通道号 (0-15)
     */
    //% blockId=zctxcode_PWMOFF block="PWMOFF|%index"
    //% weight=87
    //% blockGap=10
    //% index.min=0 index.max=15
    export function PWMOFF(index: number): void {
        setPwm(index, 0, 0);
    }

}
