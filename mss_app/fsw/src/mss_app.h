/*******************************************************************************
**
**      GSC-18128-1, "Core Flight Executive Version 6.7"
**
**      Copyright (c) 2006-2019 United States Government as represented by
**      the Administrator of the National Aeronautics and Space Administration.
**      All Rights Reserved.
**
**      Licensed under the Apache License, Version 2.0 (the "License");
**      you may not use this file except in compliance with the License.
**      You may obtain a copy of the License at
**
**        http://www.apache.org/licenses/LICENSE-2.0
**
**      Unless required by applicable law or agreed to in writing, software
**      distributed under the License is distributed on an "AS IS" BASIS,
**      WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
**      See the License for the specific language governing permissions and
**      limitations under the License.
**
** File: mss_app.h
**
** Purpose:
**   This file is main hdr file for the ros application.
**
**
*******************************************************************************/

#ifndef _mss_app_h_
#define _mss_app_h_

/*
** Required header files.
*/
#include "cfe.h"
#include "cfe_error.h"
#include "cfe_evs.h"
#include "cfe_sb.h"
#include "cfe_es.h"

#include "mss_app_perfids.h"
#include "mss_app_msgids.h"
#include "mss_app_msg.h"

/***********************************************************************/
#define MSS_APP_PIPE_DEPTH 32 /* Depth of the Command Pipe for Application */
/************************************************************************
** Type Definitions
*************************************************************************/

typedef struct
{
    /*
    ** Command interface counters...
    */
    uint8 CmdCounter;
    uint8 ErrCounter;

    uint32 square_counter;
    uint32 hk_counter;

    // Housekeeping telemetry packet...
    MSSAppHkTlm_t HkTlm;

    // Run Status variable used in the main processing loop
    uint32 RunStatus;

    /*
    ** Operational data (not reported in housekeeping)...
    */
    CFE_SB_PipeId_t CommandPipe;

    /*
    ** Initialization data (not reported in housekeeping)...
    */
    char   PipeName[CFE_MISSION_MAX_API_LEN];
    uint16 PipeDepth;

    CFE_EVS_BinFilter_t EventFilters[MSS_APP_EVENT_COUNTS];

} MSSAppData_t;

/****************************************************************************/
/*
** Local function prototypes.
**
** Note: Except for the entry point (MSSAppMain), these
**       functions are not called from any other source module.
*/
void  MSSAppMain(void);

int32 MSSAppInit(void);
bool getString(char _input_string[], int _input_size, int _start_index, char _output_string[], int *_end_index);

void  MSSAppProcessCommandPacket(CFE_SB_Buffer_t *SBBufPtr);
void  MSSAppProcessGroundCommand(CFE_SB_Buffer_t *SBBufPtr);

int32 MSSAppReportHousekeeping(const CFE_MSG_CommandHeader_t *Msg);
void MSSAppProcessFlightOdom(CFE_SB_Buffer_t *SBBufPtr);

int32 MSSAppNoop(const MSSAppNoopCmd_t *Msg);

bool MSSAppVerifyCmdLength(CFE_MSG_Message_t *MsgPtr, size_t ExpectedLength);


#endif /* _mss_app_h_ */
