################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (11.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.c 

OBJS += \
./3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.o 

C_DEPS += \
./3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.d 


# Each subdirectory must supply rules for building sources it contributes
3rdParty/FreeRTOS/Source/portable/MemMang/%.o 3rdParty/FreeRTOS/Source/portable/MemMang/%.su 3rdParty/FreeRTOS/Source/portable/MemMang/%.cyclo: ../3rdParty/FreeRTOS/Source/portable/MemMang/%.c 3rdParty/FreeRTOS/Source/portable/MemMang/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32L4S5xx -c -I../Core/Inc -I../Drivers/STM32L4xx_HAL_Driver/Inc -I../Drivers/STM32L4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32L4xx/Include -I../Drivers/CMSIS/Include -I/AHD_Altitude/Drivers/BSP -I/AHD_Altitude/3rdParty -I"C:/Users/phamt/STM32CubeIDE/workspace_1.13.0/AHD_Altitude/3rdParty" -I"C:/Users/phamt/STM32CubeIDE/workspace_1.13.0/AHD_Altitude/3rdParty/FreeRTOS/Source/include" -I"C:/Users/phamt/STM32CubeIDE/workspace_1.13.0/AHD_Altitude/Drivers/BSP/Components/hts221" -I"C:/Users/phamt/STM32CubeIDE/workspace_1.13.0/AHD_Altitude/Drivers/BSP/B-L4S5I-IOT01" -I/AHD_Altitude/3rdParty/FreeRTOS/Source/portable -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-3rdParty-2f-FreeRTOS-2f-Source-2f-portable-2f-MemMang

clean-3rdParty-2f-FreeRTOS-2f-Source-2f-portable-2f-MemMang:
	-$(RM) ./3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.cyclo ./3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.d ./3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.o ./3rdParty/FreeRTOS/Source/portable/MemMang/heap_4.su

.PHONY: clean-3rdParty-2f-FreeRTOS-2f-Source-2f-portable-2f-MemMang

