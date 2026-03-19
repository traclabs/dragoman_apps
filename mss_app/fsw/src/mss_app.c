/*******************************************************************************
**
** File: mss_app.c
**
** Purpose:
**   This file contains the source code for the ros App.
**
*******************************************************************************/

#include "mss_app_events.h"
#include "mss_app_version.h"
#include "mss_app.h"
#include "mss_app_table.h"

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
#include "robot_comm_udp_mss.h"

// Global data
MSSAppData_t MSSAppData;
CommData_t commData;

// Motion command status enum
typedef enum
{
    MOTION_STATUS_IDLE = 0,
    MOTION_STATUS_IN_PROGRESS = 1,
    MOTION_STATUS_DONE = 2
} MotionStatus_t;

typedef struct
{
    CFE_MSG_TelemetryHeader_t  TlmHeader;
    float joints_boom_clpa[4];
    float joints_etvcg[8];
    float joints_canadarm[7];
    float joints_dextre_arm_1[7];
    float joints_dextre_arm_2[7];
    float joint_dextre_body;
    float joint_mbs;
    float port_bga[4];
    float port_sarj;
    float starboard_bga[4];
    float starboard_sarj;
    float joints_outrigger[4];
    uint8_t motion_status_mbs;
    uint8_t motion_status_canadarm2;
    uint8_t motion_status_dextre_body;
    uint8_t motion_status_dextre_arm_1;
    uint8_t motion_status_dextre_arm_2;
    uint8_t motion_status_sarj;
    uint8_t motion_status_port_bga;
    uint8_t motion_status_starboard_bga;

} JointStateData_t;

typedef struct
{
    CFE_MSG_CommandHeader_t  TlmHeader;
    char group_state[30+30];
    //char state[30];
} GroupCommandData_t;

typedef struct
{
    CFE_MSG_CommandHeader_t  TlmHeader;
    char battery_name[30];
} BatteryCommandData_t;

JointStateData_t tlm_joint_state;
GroupCommandData_t cmd_group;
BatteryCommandData_t cmd_battery;

void HighRateControlLoop(void);


/**
 * @brief Application entry point and main process loop
 */
void MSSAppMain(void)
{
    int32            status;
    CFE_SB_Buffer_t *SBBufPtr;

    CFE_ES_PerfLogEntry(MSS_APP_PERF_ID);

    // Initialize
    status = MSSAppInit();
    if (status != CFE_SUCCESS)
    {   perror("Setting run status to be error !");
        MSSAppData.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    // Start communication with the executable that controls robot in ROS, using a socket
    CFE_ES_WriteToSysLog("MSS App: Start comm, cfs port: %d ip: %s robot port: %d ip: %s ******* \n",
                          CFS_PORT, CFS_IP, ROBOT_PORT, ROBOT_IP);
    if(!setupComm(&commData, CFS_PORT, ROBOT_PORT, CFS_IP, ROBOT_IP))
    {
       perror("Error setting up communication to the robot using sockets");
       MSSAppData.RunStatus = CFE_ES_RunStatus_APP_ERROR;
    }

    // Run loop
    while (CFE_ES_RunLoop(&MSSAppData.RunStatus) == true)
    {
        // Performance Log Exit Stamp
        CFE_ES_PerfLogExit(MSS_APP_PERF_ID);

        // Pend on receipt of command packet
        status = CFE_SB_ReceiveBuffer(&SBBufPtr, MSSAppData.CommandPipe, CFE_SB_PEND_FOREVER);

        if (status == CFE_SUCCESS)
        {
            MSSAppProcessCommandPacket(SBBufPtr);
        }
        else
        {
            CFE_EVS_SendEvent(MSS_APP_PIPE_ERR_EID, CFE_EVS_EventType_ERROR,
                              "MSS App: SB Pipe Read Error, App Will Exit");
            MSSAppData.RunStatus = CFE_ES_RunStatus_APP_ERROR;
        }

        // Performance Log Entry Stamp
        CFE_ES_PerfLogEntry(MSS_APP_PERF_ID);
    }

    // Performance Log Exit Stamp
    CFE_ES_PerfLogExit(MSS_APP_PERF_ID);

    CFE_ES_ExitApp(MSSAppData.RunStatus);
}

/**
 * @brief Initialize app
 */
int32 MSSAppInit(void)
{
    int32 status;
    MSSAppData.RunStatus = CFE_ES_RunStatus_APP_RUN;

    // Initialize app command execution counters
    MSSAppData.CmdCounter = 0;
    MSSAppData.ErrCounter = 0;
    MSSAppData.square_counter = 0;
    MSSAppData.hk_counter = 0;

    // Initialize app configuration data
    MSSAppData.PipeDepth = MSS_APP_PIPE_DEPTH;

    strncpy(MSSAppData.PipeName, "MSS_APP_PIPE", sizeof(MSSAppData.PipeName));
    MSSAppData.PipeName[sizeof(MSSAppData.PipeName) - 1] = 0;

    // Initialize event filter table...
    MSSAppData.EventFilters[0].EventID = MSS_APP_STARTUP_INF_EID;
    MSSAppData.EventFilters[0].Mask    = 0x0000;
    MSSAppData.EventFilters[1].EventID = MSS_APP_COMMAND_ERR_EID;
    MSSAppData.EventFilters[1].Mask    = 0x0000;
    MSSAppData.EventFilters[2].EventID = MSS_APP_COMMANDNOP_INF_EID;
    MSSAppData.EventFilters[2].Mask    = 0x0000;
    MSSAppData.EventFilters[3].EventID = MSS_APP_COMMANDCMD_INF_EID;
    MSSAppData.EventFilters[3].Mask    = 0x0000;
    MSSAppData.EventFilters[4].EventID = MSS_APP_INVALID_MSGID_ERR_EID;
    MSSAppData.EventFilters[4].Mask    = 0x0000;
    MSSAppData.EventFilters[5].EventID = MSS_APP_LEN_ERR_EID;
    MSSAppData.EventFilters[5].Mask    = 0x0000;
    MSSAppData.EventFilters[6].EventID = MSS_APP_PIPE_ERR_EID;
    MSSAppData.EventFilters[6].Mask    = 0x0000;

    status = CFE_EVS_Register(MSSAppData.EventFilters, MSS_APP_EVENT_COUNTS, CFE_EVS_EventFilter_BINARY);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("MSSApp: Error Registering Events, RC = 0x%08lX\n", (unsigned long)status);
        return (status);
    }

    // Initialize housekeeping packet (clear user data area).
    CFE_MSG_Init(&MSSAppData.HkTlm.TlmHeader.Msg, CFE_SB_ValueToMsgId(MSS_APP_HK_TLM_MID), sizeof(MSSAppData.HkTlm));

    CFE_MSG_Init(&tlm_joint_state.TlmHeader.Msg, CFE_SB_ValueToMsgId(MSS_APP_TLM_MID), sizeof(tlm_joint_state) );

    // Create Software Bus message pipe.
    status = CFE_SB_CreatePipe(&MSSAppData.CommandPipe, MSSAppData.PipeDepth, MSSAppData.PipeName);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("MSS App: Error creating pipe, RC = 0x%08lX\n", (unsigned long)status);
        return (status);
    }

    // Subscribe to Housekeeping request commands
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(MSS_APP_SEND_HK_MID), MSSAppData.CommandPipe);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("MSS App: Error Subscribing to HK request, RC = 0x%08lX\n", (unsigned long)status);
        return (status);
    }

    // Subscribe to ground command packets
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(MSS_APP_CMD_MID), MSSAppData.CommandPipe);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("MSS App: Error Subscribing to Command, RC = 0x%08lX\n", (unsigned long)status);

        return (status);
    }

    // Subscribe to HR wakeup
    status = CFE_SB_Subscribe(CFE_SB_ValueToMsgId(MSS_APP_HR_CONTROL_MID), MSSAppData.CommandPipe);
    if (status != CFE_SUCCESS)
    {
        CFE_ES_WriteToSysLog("MSS App: Error Subscribing to HR Wakeup Command, RC = 0x%08lX\n", (unsigned long)status);

        return (status);
    }

    CFE_EVS_SendEvent(MSS_APP_STARTUP_INF_EID, CFE_EVS_EventType_INFORMATION, "MSS App Initialized.%s",
                      MSS_APP_VERSION_STRING);

    return (CFE_SUCCESS);
}


/**
 * @function:  MSSAppProcessCommandPacket
 */
void MSSAppProcessCommandPacket(CFE_SB_Buffer_t *SBBufPtr)
{
    CFE_SB_MsgId_t MsgId = CFE_SB_INVALID_MSG_ID;

    CFE_MSG_GetMsgId(&SBBufPtr->Msg, &MsgId);
    switch (CFE_SB_MsgIdToValue(MsgId))
    {
        case MSS_APP_CMD_MID:
            MSSAppProcessGroundCommand(SBBufPtr);
            break;

        case MSS_APP_SEND_HK_MID:
            MSSAppReportHousekeeping((CFE_MSG_CommandHeader_t *)SBBufPtr);
            break;

        case MSS_APP_HR_CONTROL_MID:
            HighRateControlLoop();
            break;

        default:
            CFE_EVS_SendEvent(MSS_APP_INVALID_MSGID_ERR_EID, CFE_EVS_EventType_ERROR,
                              "MSS App: invalid command packet,MID = 0x%x", (unsigned int)CFE_SB_MsgIdToValue(MsgId));
            break;
    }

    return;

}


/**
 * @function MSSAppProcessGroundCommand
 * @brief MSS App ground commands
 */
void MSSAppProcessGroundCommand(CFE_SB_Buffer_t *SBBufPtr)
{
    CFE_MSG_FcnCode_t CommandCode = 0;
    CFE_MSG_GetFcnCode(&SBBufPtr->Msg, &CommandCode);

    // Process "known" MSS App ground commands
    switch (CommandCode)
    {
        case MSS_APP_NOOP_CC:
            if (MSSAppVerifyCmdLength(&SBBufPtr->Msg, sizeof(MSSAppNoopCmd_t)))
            {
                MSSAppNoop((MSSAppNoopCmd_t *)SBBufPtr);
            }

            break;

        case MSS_APP_CMD_CC:
        {
            memcpy(&cmd_group, SBBufPtr, sizeof(cmd_group));

            char group[30]; char state[30];
            int end_group; int end_state;

            getString(cmd_group.group_state, 60,  0, group, &end_group);
            getString(cmd_group.group_state, 60, end_group + 1, state, &end_state);

            OS_printf("Cmd group pose: %s  , state: %s \n", group, state);


            // Send data to robot using the socket
            sendGroupCmd(&commData, group, state);
        }
             break;

        case MSS_APP_GRASP_BATTERY_CC:
        {
            memcpy(&cmd_battery, SBBufPtr, sizeof(cmd_battery));
            OS_printf("Cmd grasp battery: %s \n", cmd_battery.battery_name);

            // Send grasp command to robot using the socket
            sendBatteryCmd(&commData, cmd_battery.battery_name, "grasp");
        }
             break;

        case MSS_APP_RELEASE_BATTERY_CC:
        {
            memcpy(&cmd_battery, SBBufPtr, sizeof(cmd_battery));
            OS_printf("Cmd release battery: %s \n", cmd_battery.battery_name);

            // Send release command to robot using the socket
            sendBatteryCmd(&commData, cmd_battery.battery_name, "release");
        }
             break;

        /* default case already found during FC vs length test */
        default:
            CFE_EVS_SendEvent(MSS_APP_COMMAND_ERR_EID, CFE_EVS_EventType_ERROR,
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
 *  Name:  MSSAppReportHousekeeping
 */
int32 MSSAppReportHousekeeping(const CFE_MSG_CommandHeader_t *Msg)
{
    {
     // Read telemetry, if any
     int32_t sec; uint32_t nanosec;

     if(!receiveJointStateTlm(&commData,
       tlm_joint_state.joints_boom_clpa,
       tlm_joint_state.joints_etvcg,
       tlm_joint_state.joints_canadarm,
       tlm_joint_state.joints_dextre_arm_1,
       tlm_joint_state.joints_dextre_arm_2,
       &tlm_joint_state.joint_dextre_body,
       &tlm_joint_state.joint_mbs,
       tlm_joint_state.port_bga, &tlm_joint_state.port_sarj,
       tlm_joint_state.starboard_bga, &tlm_joint_state.starboard_sarj,
       tlm_joint_state.joints_outrigger,
       &tlm_joint_state.motion_status_mbs,
       &tlm_joint_state.motion_status_canadarm2,
       &tlm_joint_state.motion_status_dextre_body,
       &tlm_joint_state.motion_status_dextre_arm_1,
       &tlm_joint_state.motion_status_dextre_arm_2,
       &tlm_joint_state.motion_status_sarj,
       &tlm_joint_state.motion_status_port_bga,
       &tlm_joint_state.motion_status_starboard_bga,
       &sec, &nanosec))
       return CFE_SUCCESS;

     OS_printf("Size of tlm header: %ld, size of Tlm data size: %ld. data canadarm: %f %f %f %f %f %f %f \n",
            sizeof(CFE_MSG_TelemetryHeader_t), sizeof(tlm_joint_state),
            tlm_joint_state.joints_canadarm[0], tlm_joint_state.joints_canadarm[1], tlm_joint_state.joints_canadarm[2],
            tlm_joint_state.joints_canadarm[3], tlm_joint_state.joints_canadarm[4],
            tlm_joint_state.joints_canadarm[5], tlm_joint_state.joints_canadarm[6]);

     OS_printf("-- data joint mbs: %f \n",
            tlm_joint_state.joint_mbs);

     // If data received from robot update telemetry data
     // to send back to ground
      CFE_SB_TimeStampMsg(&tlm_joint_state.TlmHeader.Msg);

     // Send TELEMETRY back to ground (TransmitMsg)
     // update_header: If true, the sequence counter bit in the primary header will increase each time
     // If false, it will remain zero.
     bool update_header = true;
     CFE_SB_TransmitMsg(&tlm_joint_state.TlmHeader.Msg, update_header);
    }

    /*
    ** Get command execution counters...
    */
    MSSAppData.HkTlm.Payload.CommandErrorCounter = MSSAppData.ErrCounter*2;
    MSSAppData.ErrCounter++;
    MSSAppData.HkTlm.Payload.CommandCounter      = MSSAppData.CmdCounter++;

    OS_printf("MSSAppReportHousekeeping reporting: %d\n", MSSAppData.HkTlm.Payload.CommandCounter);

    CFE_SB_TimeStampMsg(&MSSAppData.HkTlm.TlmHeader.Msg);
    CFE_SB_TransmitMsg(&MSSAppData.HkTlm.TlmHeader.Msg, true);

    return CFE_SUCCESS;
}

/**
 * @brief noop command - does nothing
 */
int32 MSSAppNoop(const MSSAppNoopCmd_t *Msg)
{
    CFE_EVS_SendEvent(MSS_APP_COMMANDNOP_INF_EID, CFE_EVS_EventType_INFORMATION, "MSS App: NOOP command %s",
                      MSS_APP_VERSION);

    return CFE_SUCCESS;
}


/**
 * @brief Not used in this example
 */
void HighRateControlLoop(void) {

    // 2. Update the telemetry information
    //MSSAppOdometry_t *st = &lastOdomMsg; //MSSAppGoal.StateTlm;

    /*MSSAppData.HkTlm.Payload.state.pose.x = st->pose.x;
    MSSAppData.HkTlm.Payload.state.pose.y = st->pose.y;

    MSSAppData.HkTlm.Payload.state.twist.linear_x = st->twist.linear_x;
    MSSAppData.HkTlm.Payload.state.twist.linear_y = st->twist.linear_y;*/

    // This data is sent when a Housekeeping request is received,
    // (usually, at a low rate) so nothing sent here
    //memcpy(&st->joints, &MSSAppData.HkTlm.Payload.state, sizeof(MSSAppSSRMS_t) );

}

/*
 * @function MSSAppVerifyCmdLength
 * @brief Verify command packet length
 */
bool MSSAppVerifyCmdLength(CFE_MSG_Message_t *MsgPtr, size_t ExpectedLength)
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

        CFE_EVS_SendEvent(MSS_APP_LEN_ERR_EID, CFE_EVS_EventType_ERROR,
                          "Invalid Msg length: ID = 0x%X,  CC = %u, Len = %u, Expected = %u",
                          (unsigned int)CFE_SB_MsgIdToValue(MsgId), (unsigned int)FcnCode, (unsigned int)ActualLength,
                          (unsigned int)ExpectedLength);

        result = false;

        MSSAppData.ErrCounter++;
    }

    return (result);

}
