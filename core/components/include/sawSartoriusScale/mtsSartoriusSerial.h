// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2009-2022 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2009-03-27

#ifndef _mtsSartoriusSerial_h
#define _mtsSartoriusSerial_h

//includes from cisstlibraries
#include <cisstCommon/cmnPortability.h>
#include <cisstOSAbstraction/osaSerialPort.h>
#include <cisstMultiTask/mtsTaskContinuous.h>
#include <cisstParameterTypes/prmForceCartesianGet.h>

// Always include last
#include <sawSartoriusScale/sawSartoriusScaleExport.h>

/*!
  \brief Device wrapper for Sartorius scale (model GC 2502)

  This component assumes the following settings on the scale:
  - Serial port rate 9600, 7 chars, Odd parity checking, One bit stop and hardware flow control
  - Continuous print (menu 6 1 4)
*/

class CISST_EXPORT mtsSartoriusSerial: public mtsTaskContinuous
{
    CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_ALLOW_DEFAULT);

 protected:

    /*! Set serial port parameters to match scale's defaults */
    void SetSerialPortDefaults(void);

    /*! Setup interface and state table */
    void SetupInterface(void);

    /*! "System" Commands: */
    void SendPrintToggle(void);

 public:
    bool GetWeight(double & weightInGrams);
 protected:
    bool GetModel(std::string & modelName);
    bool ProcessBuffer(void);
    typedef const char * const_char_pointer;
    void UpdateStateTable(const const_char_pointer & buffer);

    mtsInterfaceProvided * mInterface = nullptr;

    /*! Placeholder for last weigth read */
    double m_weight;
    prmForceCartesianGet m_measured_cf;

    /*! Replies are limited to 16 chars, to be tested */
    enum {BUFFER_SIZE = 512};
    char BytesReadSoFar[BUFFER_SIZE];
    unsigned int NbBytesReadSoFar;
    char TempBuffer[BUFFER_SIZE];

    /*! Serial port instance */
    osaSerialPort SerialPort;

 public:
    mtsSartoriusSerial(const std::string & taskName,
                       const std::string & serialPortName);
    mtsSartoriusSerial(const std::string & taskName,
                       unsigned int serialPortNumber);

    // all four methods are pure virtual in mtsTaskContinous
    void Configure(const std::string & CMN_UNUSED(filename)) {};
    void Startup(void);
    void Run(void);
    void Cleanup(void);

};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsSartoriusSerial);

#endif //_mtsSartoriusSerial_h_
