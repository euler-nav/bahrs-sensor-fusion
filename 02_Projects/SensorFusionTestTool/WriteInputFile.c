/// @file WriteInputFile.c
/// @brief Matlab MEX function that writes sensor data of the sensor fusion test tool to an input file.
/// @copyright Copyright 2022. AMS Advanced Air Mobility Sensors UG. All rights reserved.

#include "mex.h"
#include "string.h"
#include <stdio.h>
#include <stdint.h>

typedef struct
{
  mxArray* opSensorIdArray;
  mxArray* opValidArray;
  mxArray* opTimeArray;
  mxArray* opSignalArray;
} SensorData;

 /*  the gateway routine.  */
void mexFunction(int nlhs, mxArray* plhs[],
  int nrhs, const mxArray* prhs[])
{
  /* check proper input and output */
  if (nrhs != 5)
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:invalidNumInputs", "Two inputs required.");
  }
  else if (nlhs > 1)
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:maxlhs", "Too many output arguments.");
  }
  else if (!mxIsChar(prhs[0]))
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:inputNotStruct", "Input 1 must be a string.");
  }
  else if (!mxIsCell(prhs[1]))
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:inputNotStruct", "Input 2 must be a cell array.");
  }
  else if (!mxIsUint8(prhs[2]))
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:inputNotUint8", "Input 3 must be a uint8 array.");
  }
  else if (!mxIsUint32(prhs[3]))
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:inputNotDouble", "Input 4 must be a double array.");
  }
  else if (!mxIsUint8(prhs[4]))
  {
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:inputNotUint8", "Input 5 must be a uint8 array.");
  }

  bool bNeedToContinue = true;

  const mxArray* opFileName = prhs[0]; // Name of the file to write
  const mxArray* opObjSensors = prhs[1]; // Sensor data cell array
  const mxArray* opSensorIdsArray = prhs[2]; // An array of sensor IDs
  const mxArray* opPerm = prhs[3]; // Index permutation
  const mxArray* opSensorIdMap = prhs[4]; // A sensor ID map

  size_t iMessageCount = mxGetNumberOfElements(opPerm); // Length of the permutation array, i. e. number of messages
  size_t iSensorCount = mxGetNumberOfElements(opObjSensors);
  size_t iSensorIdMapLen = mxGetNumberOfElements(opSensorIdMap);

  int* ipNextIndexInArray = NULL;
  SensorData* opSensorDataArray = NULL;

  // Check that there are measurements to write
  if (iSensorCount < 1)
  {
    bNeedToContinue = false;
  }
  else
  {
    // We need to allocate some auxiliary variables
    ipNextIndexInArray = malloc(iSensorCount * sizeof(int));
    opSensorDataArray = malloc(iSensorCount * sizeof(SensorData));

    if ((NULL != ipNextIndexInArray) && (NULL != opSensorDataArray))
    {
      for (int i = 0; i < iSensorCount; ++i)
      {
        ipNextIndexInArray[i] = 0;

        // Sensor data is stored as a class. Matlab C API does not allow
        // to access class properties directly. Instead the function mcGetProperty
        // makes a copy. So here we make an internal compy of the sensor data.
        mxArray* pCell = mxGetCell(opObjSensors, i);

        if (mxIsClass(pCell, "SensorData"))
        {
          opSensorDataArray[i].opSensorIdArray = mxGetProperty(pCell, 0, "sensorId");
          opSensorDataArray[i].opValidArray = mxGetProperty(pCell, 0, "valid");
          opSensorDataArray[i].opTimeArray = mxGetProperty(pCell, 0, "time");
          opSensorDataArray[i].opSignalArray = mxGetProperty(pCell, 0, "signal");
        }
        else
        {
          mexErrMsgIdAndTxt("MATLAB:WriteInputFile:badInput", "Input 1 contents is not as expected.");
        }
      }
    }
    else
    {
      bNeedToContinue = false;
    }
  }

  FILE* opFile = NULL;
  char acFileName[256];

  if (0 != mxGetString(opFileName, acFileName, 256))
  {
    bNeedToContinue = false;
    mexErrMsgIdAndTxt("MATLAB:WriteInputFile:badFileName", "Output file name argument is incorrect.");
  }

  if ((true == bNeedToContinue) && (0 == fopen_s(&opFile, acFileName, "w")))
  {
    uint8_t* upSensorIds = mxGetUint8s(opSensorIdsArray);
    uint32_t* upPerm = mxGetUint32s(opPerm);
    uint8_t* upSensorIdMap = mxGetUint8s(opSensorIdMap);

    // This is a C implementation of the loop from the Matlab function.
    for (int i = 0; i < iMessageCount; ++i)
    {
      uint8_t uSensorId = upSensorIds[upPerm[i] - 1U];
      uint8_t uIndexInObjSensors = (upSensorIdMap[uSensorId - 1U] - 1U);
      uint32_t uIndexInArray = ipNextIndexInArray[uIndexInObjSensors];

      if (mxIsDouble(opSensorDataArray[uIndexInObjSensors].opTimeArray) &&
          mxIsDouble(opSensorDataArray[uIndexInObjSensors].opSignalArray))
      {
        double* dpTimeArray = mxGetDoubles(opSensorDataArray[uIndexInObjSensors].opTimeArray);
        uint64_t uTimeUs = (uint64_t)(dpTimeArray[uIndexInArray] * 1e6);

        double* dpSignalArray = mxGetDoubles(opSensorDataArray[uIndexInObjSensors].opSignalArray);
        size_t uRows = mxGetM(opSensorDataArray[uIndexInObjSensors].opSignalArray);

        fprintf(opFile, "%lld;%d;", uTimeUs, uSensorId);

        for (unsigned uRow = 0; uRow < uRows; ++uRow)
        {
          size_t uSubscript[2];
          size_t uIndex;
          
          uSubscript[1] = uIndexInArray;
          uSubscript[0] = uRow;

          uIndex = mxCalcSingleSubscript(opSensorDataArray[uIndexInObjSensors].opSignalArray, 2, uSubscript);
          double dValue = dpSignalArray[uIndex];

          fprintf(opFile, "%f;", dValue);
        }

        fprintf(opFile, "\n");
      }
      else
      {
        mexErrMsgIdAndTxt("MATLAB:WriteInputFile:badInput", "Input 1 contents is not as expected.");
      }

      ipNextIndexInArray[uIndexInObjSensors]++;
    }
  }

  // Clean-up
  if (NULL != opFile)
  {
    fclose(opFile);
  }

  if (NULL != ipNextIndexInArray)
  {
    free(ipNextIndexInArray);
  }

  if (NULL != opSensorDataArray)
  {
    for (int i = 0; i < iSensorCount; ++i)
    {
      mxDestroyArray(opSensorDataArray[i].opSensorIdArray);
      mxDestroyArray(opSensorDataArray[i].opValidArray);
      mxDestroyArray(opSensorDataArray[i].opTimeArray);
      mxDestroyArray(opSensorDataArray[i].opSignalArray);
    }

    free(opSensorDataArray);
  }
}

