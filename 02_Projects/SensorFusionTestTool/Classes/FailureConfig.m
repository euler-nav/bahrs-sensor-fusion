%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

classdef FailureConfig
    %UNTITLED Summary of this class goes here
    %   Detailed explanation goes here
    
    properties (Access = 'private')
        startTime
        endTime
        failureType
        failureMagnitude
        signalIndex
    end
    
    methods
        function obj = FailureConfig(startTime, endTime, failureType, failureMagnitude, signalIndex)            
            if nargin == 0
                obj.startTime = 100;
                obj.endTime = 200;
                obj.failureType = "bias";
                obj.failureMagnitude = 1;
                obj.signalIndex = 1;
            else
                validateattributes(startTime, {'single', 'double'}, {'scalar'});
                validateattributes(endTime, {'single', 'double'}, {'scalar', '>=', startTime});
                validateattributes(failureType, {'char', 'string'}, {});
                validateattributes(failureMagnitude, {'single', 'double'}, {'scalar'});
                validateattributes(signalIndex, {'numeric'}, {'scalar', '>=', 1});
                assert(strcmp(failureType, "bias") || strcmp(failureType, "ramp"), "Failure type must be either ""bias"" or ""ramp"".");
                assert(signalIndex == floor(signalIndex), "Integer value is expected.");

                obj.startTime = startTime;
                obj.endTime = endTime;
                obj.failureType = failureType;
                obj.failureMagnitude = failureMagnitude;
                obj.signalIndex = signalIndex;
            end
        end
        
        function startTime = GetStartTime(obj)
            startTime = obj.startTime;
        end
        
        function endTime = GetEndTime(obj)
            endTime = obj.endTime;
        end
        
        function failureType = GetFailureType(obj)
            failureType = obj.failureType;
        end
        
        function failureMagnitude = GetFailureMagnitude(obj)
            failureMagnitude = obj.failureMagnitude;
        end
        
        function signalIndex = GetSignalIndex(obj)
            signalIndex = obj.signalIndex;
        end
    end
end

