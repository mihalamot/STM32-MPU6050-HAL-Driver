# STM32 MPU6050 HAL Driver with hardware interrupt support

Register-level MPU-6050 accelerometer/gyroscope driver for STM32 with option to enable hardware interrupts for precise sampling. MPU6050 fires a hardware interrupt on the STM32 when new data is ready.

## Hardware
- STM32 Nucleo F446RE
- MPU-6050 accelerometer/gyroscope (INT pin wired to an EXTI-capable GPIO)

## Concepts
- I2C communication 
- EXTI / hardware interrupt-driven sampling 
- FreeRTOS semaphore-based ISR-to-task signaling

## Third party
- ST HAL drivers (ST License)
- FreeRTOS (CMSIS-RTOS2 API)

## Features
- Configurable sample rate, DLPF, accel/gyro full-scale range (or use built-in defaults)
- Full read or targeted reads (accel-only, gyro-only, temp-only)
- Hardware interrupt enable/disable, pair with an EXTI callback + semaphore for interrupt-driven sampling

## Known limitations
- Severe physical shock/vibration can occasionally cause an I2C bus lockup (SDA/SCL held low by the sensor). MCU reset alone will not clear it — (known I2C failure mode). Bus recovery  is not yet implemented. Full power cycle clears it.
- Read functions use blocking HAL_I2C_Mem_Read — cannot be called directly from ISR context.

## Usage examples

**Basic:**
```c
MPU_t mpu;
mpu_init(&hi2c1, &mpu);          

while (1) {
    if (mpu_readall(&hi2c1, &mpu) == HAL_OK) {
        //access:  mpu.Ax  , mpu.Gx  ...
    }
}
```

**Custom config:**
```c
MPU_t mpu;
mpu_get_dflt_cnfg(&mpu);         // populate struct with defaults
mpu.accel_fs_sel = 2;            // override desired parameters
mpu.sample_rate_div = 3;         

mpu_init_cnfg(&hi2c1, &mpu);     
```

**Interrupt-driven sampling (recommended for consistent sample timing):**
```c
MPU_t mpu;
mpu_init(&hi2c1, &mpu);
mpu_enable_hardware_interrupts(&hi2c1);

// in HAL_GPIO_EXTI_Callback, do not call read functions directly as they are not ISR safe!:

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == MPU_INT_Pin) {
        osSemaphoreRelease(dataReadySemHandle);
    }
}

// in a FreeRTOS task:
for (;;) {
    osSemaphoreAcquire(dataReadySemHandle, osWaitForever);
    if (mpu_readall(&hi2c1, &mpu) == HAL_OK) {
        //access:  mpu.Ax  , mpu.Gx  ...
    }
}
```

**Targeted reads (lighter than full `readall`):**
```c
mpu_read_accel(&hi2c1, &mpu);   // accel only
mpu_read_gyro(&hi2c1, &mpu);    // gyro only
mpu_read_temp(&hi2c1, &mpu);    // chip temp only
```
