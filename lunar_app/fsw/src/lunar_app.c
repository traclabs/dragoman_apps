/*******************************************************************************
**
** File: lunar_app.c
**
** Purpose:
**   This file contains the source code for the ros App.
**
*******************************************************************************/

#include "lunar_app_events.h"
#include "lunar_app_version.h"
#include "lunar_app.h"
#include "lunar_app_table.h"

#include <string.h>

#include <math.h>

#define MULTIHOST

#define ROBOT_PORT 8585
#define CFS_PORT 8080

#ifdef MULTIHOST
#define ROBOT_IP "10.5.0.4" // rosfsw
#define CFS_IP "10.5.0.3"  // fsw
#else
#define ROBOT_IP "127.0.0.1" // rosfsw
#define CFS_IP "127.0.0.1"  // fsw
#endif

// Code that creates a socket and sends information from cFS to the robot
#include "robot_comm_udp_lunar.h"

// Global data
LunarAppData_t LunarAppData;
CommData_t commData;

// Navigation status enum
typedef enum
{
    NAV_STATUS_IDLE = 0,
    NAV_STATUS_IN_PROGRESS = 1,
    NAV_STATUS_DONE = 2
} NavigationStatus_t;

typedef struct __attribute__((packed))
{
    CFE_MSG_TelemetryHeader_t  TlmHeader;
    float joints[17];
    float x;
    float y;
    float z;
    float qx;
    float qy;
    float qz;
    float qw;
    uint8_t nav_status;
    float battery_voltage;
    float battery_current;
    float battery_percentage;
    uint8_t battery_charging;
    float battery_temperature;
    float solar_panel_left;
    float solar_panel_right;
    float solar_panel_rear;
} LunarTelemetryData_t;

typedef struct
{
    CFE_MSG_CommandHeader_t  TlmHeader;
    float val_1;
    float val_2;
} GenericCommandData_t;

typedef struct
{
    CFE_MSG_CommandHeader_t  TlmHeader;
    float x;
    float y;
    float theta;
} NavigationPoseCommandData_t;

LunarTelemetryData_t lunar_telemetry_data;
GenericCommandData_t cmd_generic;
NavigationPoseCommandData_t cmd_nav_pose;

void HighRateControlLoop(void);


/**
 * @brief Application entry point and main process loop
 */
void LunarAppMain(void)
{
    int32            status;
    CFE_SB_Buffer_t *SBBufPtr;

    CFE_ES_PerfLogEntry(LUNAR_APP_PERF_ID);

    // Initialize
    status = LunarAppInit();
    if (status != CFE_SUCCESS)
    {   perror("Setting run status to be error !");
        LunarAppData.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    // Start communication with the executable that controls robot in ROS, using a socket
    CFE_ES_WriteToSysLog("Lunar App: Start comm, cfs port: %d ip: %s robot port: %d ip: %s ******* \n",
                          CFS_PORT, CFS_IP, ROBOT_PORT, ROBOT_IP);
    if(!setupComm(&commData, CFS_PORT, ROBOT_PORT, CFS_IP, ROBOT_IP))
    {
       perror("Error setting up communication to the robot using sockets");
       LunarAppData.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    // Run loop
    while (CFE_ES_RunLoop(&LunarAppData.RunStatus) == true)
    {
        // Performance Log Exit Stamp
        CFE_ES_PerfLogExit(LUNAR_APP_PERF_ID);

        // Pend on receipt of command packet
        status = CFE_SB_ReceiveBuffer(&SBBufPtr, LunarAppData.CommandPipe, CFE_SB_PEND_FOREVER);

        if (status == CFE_SUCCESS)
        {
            LunarAppProcessCommandPacket(SBBufPtr);
        }
        else
        {
            CFE_EVS_SendEvent(LUNAR_APP_PIPE_ERR_EID, CFE_EVS_EventType_ERROR,
                              "Lunar App: SB Pipe Read Error, App Will Exit");
            LunarAppData.RunStatus = CFE_ES_RunStatus_APP_ERROR;
        }

        // Performance Log Entry Stamp
        CFE_ES_PerfLogEntry(LUNAR_APP_PERF_ID);
    }

    // Performance Log Exit Stamp
    CFE_ES_PerfLogExit(LUNAR_APP_PERF_ID);

    CFE_ES_ExitApp(LunarAppData.RunStatus);
}

/**
 * @brief Initialize app
 */
int32 LunarAppInit(void)
{
    int32 status;
    LunarAppData.RunStatus = CFE_ES_RunStatus_APP_RUN;

    // Initialize app command execution counters
    LunarAppData.CmdCounter = 0;
    LunarAppData.ErrCounter = 0;
    LunarAppData.square_counter = 0;
    LunarAppData.hk_counter = 0;

    // Initialize app configuration data
    LunarAppData.PipeDepth = LUNAR_APP_PIPE_DEPTH;

    strncpy(LunarAppData.PipeName, "LUNAR_APP_PIPE", sizeof(LunarAppData.PipeName));
    LunarAppData.PipeName[sizeof(LunarAppData.PipeName) - 1] = 0;

    // Initialize event filter table...
    LunarAppData.EventFilters[0].EventID = LUNAR_APP_STARTUP_INF_EID;
    LunarAppData.EventFilters[0].Mask    = 0x0000;
    LunarAppData.EventFilters[1].EventID = LUNAR_APP_COMMAND_ERR_EID;
    LunarAppData.EventFilters[1].Mask    = 0x0000;
    LunarAppData.EventFilters[2].EventID = LUNAR_APP_COMMANDNOP_INF_EID;
    LunarAppData.EventFilters[2].Mask    = 0x0000;
    LunarAppData.EventFilters[3].EventID = LUNAR_APP_COMMANDCMD_INF_EID;
    LunarAppData.EventFilters[3].Mask    = 0x0000;
    LunarAppData.EventFilters[4].EventID = LUNAR_APP_INVALID_MSGID_ERR_EID;
    LunarAppData.EventFilters[4].Mask    = 0x0000;
    LunarAppData.EventFilters[5].EventID = LUNAR_APP_LEN_ERR_EID;
    LunarAppData.EventFilters[5].Mask    = 0x0000;
    LunarAppData.EventFilters[6].EventID = LUNAR_APP_PIPE_ERR_EID;
    LunarAppData.EventFilters[6].Mask    = 0x0000;

    status = CFE_EVS_Register(LunarAppData.EventFilters, LUNAR_APP_EVENT_COUNTS, CFE_EVS_EventFilter_BINARY);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("LunarApp: Error Registering Events, RC = 0x%08lX\n", (unsigned long)status);
        return (status);
    }

    // Initialize housekeeping packet (clear user data area).
    CFE_MSG_Init(&LunarAppData.HkTlm.TlmHeader.Msg, CFE_SB_ValueToMsgId(LUNAR_APP_HK_TLM_MID), sizeof(LunarAppData.HkTlm));

    CFE_MSG_Init(&lunar_telemetry_data.TlmHeader.Msg, CFE_SB_ValueToMsgId(LUNAR_APP_TLM_MID), sizeof(lunar_telemetry_data) );

    // Create Software Bus message pipe.
    status = CFE_SB_CreatePipe(&LunarAppData.CommandPipe, LunarAppData.PipeDepth, LunarAppData.PipeName);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("Lunar App: Error creating pipe, RC = 0x%08lX\n", (unsigned long)status);
        return (status);
    }

    // Subscribe to Housekeeping request commands
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(LUNAR_APP_SEND_HK_MID), LunarAppData.CommandPipe);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("Lunar App: Error Subscribing to HK request, RC = 0x%08lX\n", (unsigned long)status);
        return (status);
    }

    // Subscribe to ground command packets
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(LUNAR_APP_CMD_MID), LunarAppData.CommandPipe);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("Lunar App: Error Subscribing to Command, RC = 0x%08lX\n", (unsigned long)status);

        return (status);
    }

    // Subscribe to HR wakeup
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(LUNAR_APP_HR_CONTROL_MID), LunarAppData.CommandPipe);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("Lunar App: Error Subscribing to HR Wakeup Command, RC = 0x%08lX\n", (unsigned long)status);

        return (status);
    }

    CFE_EVS_SendEvent(LUNAR_APP_STARTUP_INF_EID, CFE_EVS_EventType_INFORMATION, "Lunar App Initialized.%s",
                      LUNAR_APP_VERSION_STRING);
    return (CFE_SUCCESS);
}


/**
 * @function:  LunarAppProcessCommandPacket
 */
void LunarAppProcessCommandPacket(CFE_SB_Buffer_t *SBBufPtr)
{
    CFE_SB_MsgId_t MsgId = CFE_SB_INVALID_MSG_ID;

    CFE_MSG_GetMsgId(&SBBufPtr->Msg, &MsgId);
    switch (CFE_SB_MsgIdToValue(MsgId))
    {
        case LUNAR_APP_CMD_MID:
            LunarAppProcessGroundCommand(SBBufPtr);
            break;

        case LUNAR_APP_SEND_HK_MID:
            LunarAppReportHousekeeping((CFE_MSG_CommandHeader_t *)SBBufPtr);
            break;

        case LUNAR_APP_HR_CONTROL_MID:
            HighRateControlLoop();
            break;

        default:
            CFE_EVS_SendEvent(LUNAR_APP_INVALID_MSGID_ERR_EID, CFE_EVS_EventType_ERROR,
                              "Lunar App: invalid command packet,MID = 0x%x", (unsigned int)CFE_SB_MsgIdToValue(MsgId));
            break;
    }

    return;

}


/**
 * @function LunarAppProcessGroundCommand
 * @brief Lunar App ground commands
 */
void LunarAppProcessGroundCommand(CFE_SB_Buffer_t *SBBufPtr)
{
    CFE_MSG_FcnCode_t CommandCode = 0;
    CFE_MSG_GetFcnCode(&SBBufPtr->Msg, &CommandCode);

    // Process "known" Lunar App ground commands
    OS_printf("Command code: %d !!!!!!!!!!!!!!!!!!!\n", CommandCode);
    switch (CommandCode)
    {
        case LUNAR_APP_NOOP_CC:
            if (LunarAppVerifyCmdLength(&SBBufPtr->Msg, sizeof(LunarAppNoopCmd_t)))
            {
                LunarAppNoop((LunarAppNoopCmd_t *)SBBufPtr);
            }

            break;

        case LUNAR_APP_TWIST_CMD_CC:
        {
            memcpy(&cmd_generic, SBBufPtr, sizeof(cmd_generic));

            OS_printf("Cmd received: %f - %f \n", cmd_generic.val_1, cmd_generic.val_2);

            // Send data to robot using the socket
            sendTwistCmd(&commData, cmd_generic.val_1, cmd_generic.val_2);
        }
             break;

        case LUNAR_APP_CAMERA_CMD_CC:
        {
            memcpy(&cmd_generic, SBBufPtr, sizeof(cmd_generic));

            OS_printf("Camera joints received: %f - %f \n", cmd_generic.val_1, cmd_generic.val_2);

            // Send data to robot using the socket
            sendCameraCmd(&commData, cmd_generic.val_1, cmd_generic.val_2);
        }
             break;

        case LUNAR_APP_NAV_POSE_CMD_CC:
        {
            memcpy(&cmd_nav_pose, SBBufPtr, sizeof(cmd_nav_pose));

            OS_printf("Navigation pose received: x=%f, y=%f, theta=%f \n",
                      cmd_nav_pose.x, cmd_nav_pose.y, cmd_nav_pose.theta);

            // Send data to robot using the socket
            sendNavigationPoseCmd(&commData, cmd_nav_pose.x, cmd_nav_pose.y, cmd_nav_pose.theta);
        }
             break;


        /* default case already found during FC vs length test */
        default:
            CFE_EVS_SendEvent(LUNAR_APP_COMMAND_ERR_EID, CFE_EVS_EventType_ERROR,
                              "Invalid ground command code: CC = %d", CommandCode);
            break;
    }

    return;

}


bool getString(char _input_string[], int _input_size, int _start_index, char _output_string[], int *_end_index)
{
   // End of group
   *_end_index = -1;
   for(int i = _start_index; i < _input_size; ++i)
   {
      if(_input_string[i] == '\0')
      {
         *_end_index = i;
         break;
       }
   }

   if(*_end_index == -1)
     return false;

   // Fill string
   int index = 0;
   for(int i = _start_index; i <= *_end_index; ++i)
   {
      _output_string[index] = _input_string[i];
      index++;
   }

   return true;
}

/**
 *  Name:  LunarAppReportHousekeeping
 */
int32 LunarAppReportHousekeeping(const CFE_MSG_CommandHeader_t *Msg)
{
    {
     // Use local variables rather than using references to the memory-packed lunar_telemetry_data (which can cause issues because packed)
     float joints[17];
     float x, y, z, qx, qy, qz, qw;
     uint8_t nav_status;
     int32_t sec;
     uint32_t nanosec;
     float solar_left, solar_right, solar_rear;

     if(!receiveJointStateTlm(&commData,
       joints,
       &x, &y, &z,
       &qx, &qy, &qz, &qw,
       &nav_status,
       &solar_left, &solar_right, &solar_rear,
       &sec, &nanosec))
     {
       return CFE_SUCCESS;
     }

     // Copy values to packed struct
     memcpy(lunar_telemetry_data.joints, joints, sizeof(joints));
     lunar_telemetry_data.x = x;
     lunar_telemetry_data.y = y;
     lunar_telemetry_data.z = z;
     lunar_telemetry_data.qx = qx;
     lunar_telemetry_data.qy = qy;
     lunar_telemetry_data.qz = qz;
     lunar_telemetry_data.qw = qw;
     lunar_telemetry_data.nav_status = nav_status;

     // Hardcode battery telemetry values
     lunar_telemetry_data.battery_voltage = 24.5f;       // 24.5 V
     lunar_telemetry_data.battery_current = 2.3f;        // 2.3 A
     lunar_telemetry_data.battery_percentage = 75.0f;    // 75%
     lunar_telemetry_data.battery_charging = 0;          // Not charging
     lunar_telemetry_data.battery_temperature = 25.0f;   // 25°C

     // Solar panel data from simulation
     lunar_telemetry_data.solar_panel_left = solar_left;
     lunar_telemetry_data.solar_panel_right = solar_right;
     lunar_telemetry_data.solar_panel_rear = solar_rear;

     OS_printf("Size of tlm header: %ld, size of Tlm data size: %ld. data pose: %f %f %f -- %f %f %f %f, nav_status: %d, battery: %f V, %f A, %f%%, charging: %d, temp: %f C, solar: %f %f %f W\n",
            sizeof(CFE_MSG_TelemetryHeader_t), sizeof(lunar_telemetry_data),
            lunar_telemetry_data.x, lunar_telemetry_data.y, lunar_telemetry_data.z,
            lunar_telemetry_data.qx, lunar_telemetry_data.qy, lunar_telemetry_data.qz, lunar_telemetry_data.qw,
            lunar_telemetry_data.nav_status,
            lunar_telemetry_data.battery_voltage, lunar_telemetry_data.battery_current,
            lunar_telemetry_data.battery_percentage, lunar_telemetry_data.battery_charging,
            lunar_telemetry_data.battery_temperature,
            lunar_telemetry_data.solar_panel_left, lunar_telemetry_data.solar_panel_right, lunar_telemetry_data.solar_panel_rear);

     // If data received from robot update telemetry data
     // to send back to ground
     CFE_SB_TimeStampMsg(&lunar_telemetry_data.TlmHeader.Msg);

     // Send TELEMETRY back to ground (TransmitMsg)
     // update_header: If true, the sequence counter bit in the primary header will increase each time
     // If false, it will remain zero.
     bool update_header = true;
     CFE_SB_TransmitMsg(&lunar_telemetry_data.TlmHeader.Msg, update_header);
    }

    /*
    ** Get command execution counters...
    */
    LunarAppData.HkTlm.Payload.CommandErrorCounter = LunarAppData.ErrCounter*2;
    LunarAppData.ErrCounter++;
    LunarAppData.HkTlm.Payload.CommandCounter      = LunarAppData.CmdCounter++;

    OS_printf("LunarAppReportHousekeeping reporting: %d\n", LunarAppData.HkTlm.Payload.CommandCounter);

    CFE_SB_TimeStampMsg(&LunarAppData.HkTlm.TlmHeader.Msg);
    CFE_SB_TransmitMsg(&LunarAppData.HkTlm.TlmHeader.Msg, true);

    return CFE_SUCCESS;
}

/**
 * @brief noop command - does nothing
 */
int32 LunarAppNoop(const LunarAppNoopCmd_t *Msg)
{
    CFE_EVS_SendEvent(LUNAR_APP_COMMANDNOP_INF_EID, CFE_EVS_EventType_INFORMATION, "Lunar App: NOOP command %s",
                      LUNAR_APP_VERSION);

    return CFE_SUCCESS;
}


/**
 * @brief Not used in this example
 */
void HighRateControlLoop(void) {

    // 2. Update the telemetry information
    //LunarAppOdometry_t *st = &lastOdomMsg; //LunarAppGoal.StateTlm;

    /*LunarAppData.HkTlm.Payload.state.pose.x = st->pose.x;
    LunarAppData.HkTlm.Payload.state.pose.y = st->pose.y;

    LunarAppData.HkTlm.Payload.state.twist.linear_x = st->twist.linear_x;
    LunarAppData.HkTlm.Payload.state.twist.linear_y = st->twist.linear_y;*/

    // This data is sent when a Housekeeping request is received,
    // (usually, at a low rate) so nothing sent here
    //memcpy(&st->joints, &LunarAppData.HkTlm.Payload.state, sizeof(LunarAppSSRMS_t) );

}

/*
 * @function LunarAppVerifyCmdLength
 * @brief Verify command packet length
 */
bool LunarAppVerifyCmdLength(CFE_MSG_Message_t *MsgPtr, size_t ExpectedLength)
{
    bool              result       = true;
    size_t            ActualLength = 0;
    CFE_SB_MsgId_t    MsgId        = CFE_SB_INVALID_MSG_ID;
    CFE_MSG_FcnCode_t FcnCode      = 0;

    CFE_MSG_GetSize(MsgPtr, &ActualLength);

    // Verify the command packet length.
    if (ExpectedLength != ActualLength)
    {
        CFE_MSG_GetMsgId(MsgPtr, &MsgId);
        CFE_MSG_GetFcnCode(MsgPtr, &FcnCode);

        CFE_EVS_SendEvent(LUNAR_APP_LEN_ERR_EID, CFE_EVS_EventType_ERROR,
                          "Invalid Msg length: ID = 0x%X,  CC = %u, Len = %u, Expected = %u",
                          (unsigned int)CFE_SB_MsgIdToValue(MsgId), (unsigned int)FcnCode, (unsigned int)ActualLength,
                          (unsigned int)ExpectedLength);

        result = false;

        LunarAppData.ErrCounter++;
    }

    return (result);

}
