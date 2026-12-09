#include "stm32f10x.h"                  // Device header
#include "MyI2C2.h"
#include "VL53L1X_api.h"

uint8_t dev = 0x52;

void VL53L1X_Init(void)
{
	MyI2C2_Init();
	
	/* This function must to be called to initialize the sensor with the default setting  */
	VL53L1X_SensorInit(dev);
	/* Optional functions to be used to change the main ranging parameters according the application requirements to get the best ranging performances */
	VL53L1X_SetDistanceMode(dev, 2); /* 1=short, 2=long */
	VL53L1X_SetTimingBudgetInMs(dev, 100); /* in ms possible values [20, 50, 100, 200, 500] */
	VL53L1X_SetInterMeasurementInMs(dev, 100); /* in ms, IM must be > = TB */

	VL53L1X_StartRanging(dev);   /* This function has to be called to enable the ranging */
}

uint16_t VL53L1X_GetID(void)
{
	uint16_t ID;
	VL53L1X_GetSensorId(dev, &ID);
	return ID;
}

uint16_t VL53L1X_GetData(void)
{
	uint16_t Distance;
	VL53L1X_GetDistance(dev, &Distance);
	return Distance;
}
