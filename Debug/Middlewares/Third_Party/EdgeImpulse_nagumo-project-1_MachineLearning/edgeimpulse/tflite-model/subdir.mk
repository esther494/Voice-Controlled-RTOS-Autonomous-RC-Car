################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
CPP_SRCS += \
../Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.cpp 

OBJS += \
./Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.o 

CPP_DEPS += \
./Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.d 


# Each subdirectory must supply rules for building sources it contributes
Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/%.o Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/%.su Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/%.cyclo: ../Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/%.cpp Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/subdir.mk
	arm-none-eabi-g++ "$<" -mcpu=cortex-m4 -std=gnu++14 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F401xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I"C:/Users/esthe/Documents/Voice-Controlled RTOS-Based Autonomous RC Car/EdgeImpulse/edge-impulse-sdk" -I"C:/Users/esthe/Documents/Voice-Controlled RTOS-Based Autonomous RC Car/EdgeImpulse/model-parameters" -I"C:/Users/esthe/Documents/Voice-Controlled RTOS-Based Autonomous RC Car/EdgeImpulse" -I"C:/Users/esthe/Documents/Voice-Controlled RTOS-Based Autonomous RC Car/EdgeImpulse/edge-impulse-sdk/porting/stm32-cubeai" -I"C:/Users/esthe/Documents/Voice-Controlled RTOS-Based Autonomous RC Car/EdgeImpulse/edge-impulse-sdk/porting" -I"C:/Users/esthe/Documents/Voice-Controlled RTOS-Based Autonomous RC Car/EdgeImpulse/tflite-model" -I../Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/ -O0 -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti -fno-use-cxa-atexit -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Middlewares-2f-Third_Party-2f-EdgeImpulse_nagumo-2d-project-2d-1_MachineLearning-2f-edgeimpulse-2f-tflite-2d-model

clean-Middlewares-2f-Third_Party-2f-EdgeImpulse_nagumo-2d-project-2d-1_MachineLearning-2f-edgeimpulse-2f-tflite-2d-model:
	-$(RM) ./Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.cyclo ./Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.d ./Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.o ./Middlewares/Third_Party/EdgeImpulse_nagumo-project-1_MachineLearning/edgeimpulse/tflite-model/tflite_learn_795405_5_compiled.su

.PHONY: clean-Middlewares-2f-Third_Party-2f-EdgeImpulse_nagumo-2d-project-2d-1_MachineLearning-2f-edgeimpulse-2f-tflite-2d-model

