%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

classdef SensorId
    %SENSORENUM Summary of this class goes here
    %   Detailed explanation goes here

    properties (Constant)
        UNKNOWN = uint8(0)
        SCHA63T = uint8(1)
        BMP384 = uint8(2)
        ICM20789IMU1 = uint8(3)
        ICM20789IMU2 = uint8(4)
        ICM20789BARO1 = uint8(5)
        ICM20789BARO2 = uint8(6)
        BMM150X1 = uint8(7)
        BMM150X2 = uint8(8)
        MMC5983 = uint8(9)
        BMI270 = uint8(13)
        ASM330 = uint8(14)
        ICP20100 = uint8(15)
        LPS22 = uint8(16)
        BMM350 = uint8(17)
        LIS3MDL = uint8(18)
    end
end

