%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

classdef SensorIdMap
    %SENSORIDMAP Summary of this class goes here
    %   Detailed explanation goes here
    
    properties (Access = 'private')
        idMap
    end
    
    methods
        function obj = SensorIdMap(listOfSensorIds)
            %SENSORIDMAP Construct an instance of this class
            %   Detailed explanation goes here
            obj.idMap = zeros(1, max(listOfSensorIds));
            
            for i=1:1:length(listOfSensorIds)
                obj.idMap(listOfSensorIds(i)) = i;
            end
        end
        
        function ind = GetIndex(obj, sensorId)
            %GetIndex Summary of this method goes here
            %   Detailed explanation goes here

            assert(strcmp(class(sensorId), class(SensorId.UNKNOWN)));
            assert(sensorId <= length(obj.idMap));

            ind = obj.idMap(sensorId);
        end

        function map = GetIdMap(obj)
            %GetIndex Summary of this method goes here
            %   Detailed explanation goes here
            map = obj.idMap;
        end
    end
end

