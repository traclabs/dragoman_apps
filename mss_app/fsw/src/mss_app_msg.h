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
** File: mss_app_msg.h
**
** Purpose:
**  Define MSS App Messages and info
**
** Notes:
**
**
*******************************************************************************/
#ifndef _mss_app_msg_h_
#define _mss_app_msg_h_

/**
 * MSSApp command codes
 */
#define MSS_APP_NOOP_CC           0
#define MSS_APP_CMD_CC            1
#define MSS_APP_GRASP_BATTERY_CC  2
#define MSS_APP_RELEASE_BATTERY_CC 3

/*************************************************************************/

/*
** Type definition (generic "no arguments" command)
*/
typedef struct
{
   CFE_MSG_CommandHeader_t CmdHeader;
} MSSAppNoArgsCmd_t;


/*
** The following commands all share the "NoArgs" format
**
** They are each given their own type name matching the command name, which
** allows them to change independently in the future without changing the prototype
** of the handler function
*/
typedef MSSAppNoArgsCmd_t MSSAppNoopCmd_t;

/*************************************************************************/

typedef struct
{
    uint8 CommandErrorCounter;
    uint8 CommandCounter;
    //MSSAppOdometry_t state;
} MSSAppHkTlmPayload_t;

typedef struct
{
    CFE_MSG_TelemetryHeader_t  TlmHeader; /**< \brief Telemetry header */
    MSSAppHkTlmPayload_t Payload;   /**< \brief Telemetry payload */
} MSSAppHkTlm_t;



#endif /* _mss_app_msg_h_ */

/************************/
/*  End of File Comment */
/************************/



















