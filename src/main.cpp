/*
  CANOpen source code (V1.0) for comunication with EPOS4 50/5 Maxon motor(TeensyMicromod).
  Created: 2023-10-15
  Modified: 2023-11-25
  By: Udom K.(NECTEC)
*/
//#include <ModbusMaster.h>
//#include <ModbusSlave.h>
#include <JY901.h>
#include <Arduino.h>
#include <TimerOne.h>
//#include <ODriveArduino.h>
#include <stdio.h>
#include <FlexCAN_T4.h>           // https://github.com/tonton81/FlexCAN_T4
#include <TimerOne.h>

#define DLC                       8   


/* EPOS4 COB-ID */
#define NMT_COBID                 0x000
#define EMERG_COBID               0x080
#define BOOTUP_COBID              0x700
#define TSDO_COBID                0x600   
#define RSDO_COBID                0x580            
#define TPDO1_COBID               0x200     
#define TPDO2_COBID               0x300 
#define TPDO3_COBID               0x400 
#define TPDO4_COBID               0x500 
#define RPDO1_COBID               0x180       
#define RPDO2_COBID               0x280     
#define RPDO3_COBID               0x380     
#define RPDO4_COBID               0x480     

#define SDO_Expedited_1           0x2F
#define SDO_Expedited_2           0x2B
#define SDO_Expedited_3           0x27
#define SDO_Expedited_4           0x23
#define RSDO_Expedited_4          0x40
#define SDO_Error_Msg             0x80

/* EPOS4 Network Management Command */
#define NMT_Operation             0x01            // Switch to the "Operational" state
#define NMT_Stop                  0x02            // Switch to the "Stop" state
#define NMT_Query                 0x03            // Query NMT state command
#define NMT_PreOperation          0x80            // Switch to the "Pre-Operational" state
#define NMT_Reset_Node            0x81            // Reset Node
#define NMT_Reset_communiction    0x82            // Reset Communication



#define ReceiveTimeOut            500            // Maximum for waiting answer from EPOS4 in milli second
#define Acceleration              5000            // rpm/s^2 
#define Deceleration              5000            // rpm/s^2 
#define MaxVelocity               3000            // rpm/s
#define ProfileQuickDecel         10000           // rpm/s^2  




// CiA402 CANOpen EPOS4 Object Dictionary 
#define Controlword_Obj           0x6040
#define Statusword_Obj            0x6041
#define OperationMode_Obj         0x6060
#define MotionProfileType_Obj     0x6086
#define TargetPosition_Obj        0x607A
#define DemandPosition_Obj        0x6062
#define TargetVelocity_Obj        0x60FF
#define DemandVelocity_Obj        0x606B
#define ProfileVelocity_Obj       0x6081
#define MaxProfileVelocity_Obj    0x607F
#define MaxMotorSpeed_Obj         0x6080
#define MaxGearInputSpeed_Obj     0x3003
#define MaxAcceleration_Obj       0x60C5
#define ProfileAcceleration_Obj   0x6083
#define ProfileDeceleration_Obj   0x6084
#define ActualPosition_Obj        0x6062
#define ActualVelocity_Obj        0x606B
#define PositionWindow_Obj        0x6067
#define SoftwarePositionLimit_Obj 0x607D
#define HomingMethod_Obj          0x6098
#define HomingSpeed_Obj           0x6099
#define HomingAcceleration_Obj    0x609A
#define HomeOffsetMove_Obj        0x30B1
#define HomePosition              0x30B0
#define HomingCurrentThreshold    0x30B2

/* EPOS4 Statusword */
#define EPOS4_BIT15               0x8000          // bit code: position referenced to home position
#define EPOS4_BIT14               0x4000          // bit code: refresh cycle of power stage
#define EPOS4_BIT13               0x2000          // bit code: OpMode specific, some error
#define EPOS4_BIT12               0x1000          // bit code: OpMode specific
#define EPOS4_BIT11               0x0800          // bit code: NOT USED
#define EPOS4_BIT10               0x0400          // bit code: Target reached
#define EPOS4_BIT09               0x0200          // bit code: Remote (?)
#define EPOS4_BIT08               0x0100          // bit code: offset current measured (?)
#define EPOS4_BIT07               0x0080          // bit code: WARNING
#define EPOS4_BIT06               0x0040          // bit code: switch on disable
#define EPOS4_BIT05               0x0020          // bit code: quick stop
#define EPOS4_BIT04               0x0010          // bit code: voltage enabled
#define EPOS4_BIT03               0x0008          // bit code: FAULT
#define EPOS4_BIT02               0x0004          // bit code: operation enable
#define EPOS4_BIT01               0x0002          // bit code: switched on
#define EPOS4_BIT00               0x0001          // bit code: ready to switch on


#define PPM_MODE                  0x01             // Profile Position Mode
#define PVM_MODE                  0x03             // Profile Velocity Mode
#define PVT_MODE                  0x07             // Interpolated Position Mode
#define PM_MODE                   0xFF             // Position Mode (Electronic Gear)
#define VM_MODE                   0xFE             // Velocity Mode (Electronic Gear)
#define CM_MODE                   0xFD             // Current Mode
#define HM_MODE                   0x06             // Homing Mode

#define DIR_POS                   0
#define DIR_NEG                   1
#define STEP                      10


typedef enum axis_s{
  axis1 = 1,
  axis2 = 2
}epos4_axis;


typedef struct epos4_s {
  uint32_t cobid;
  uint32_t bootup_ID1;
  uint32_t bootup_ID2;
  uint16_t cmd;
  uint8_t mode;
  bool Err_Flag;
  int32_t ProfileAcceleration;
  int32_t ProfileDeceleration;
  int32_t MaxProfileVelocity;
  int32_t TargetVelocity;
  int32_t TargetPosition;
  int32_t TargetTorque;
  int32_t ActualVelocity;
  int32_t ActualPosition;
  int32_t ActualTorque;
  int32_t StatusWord;
  int32_t ControlWord;


} epos4_t;


FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can2;

CAN_message_t msg;
CAN_message_t revPACKET;
epos4_t epos4; 
uint16_t count = 0;

int LED  = 13;                                        // LED status TeensyMicromod
const int PWM0 = 3;
const int PWM1 = 2;
float motor_pwm1;
float motor_pwm2;


bool CAN2_ReceiveFrame()
{
  unsigned long timer_out = millis();

  for ( uint8_t i = 0; i <revPACKET.len ; i++ ) revPACKET.buf[i] = 0;

  revPACKET.id = 0x000000;

  while ((revPACKET.id == 0x000000) and (millis()-timer_out < ReceiveTimeOut))
  {
    if(can2.read(revPACKET))
    { 

      if (revPACKET.id == 0x000701) epos4.bootup_ID1 = 0x000701;
      if (revPACKET.id == 0x000702) epos4.bootup_ID2 = 0x000702;
      
    }
  }

  // Check CANOpen EPOS4 Time out:
  if (millis()-timer_out >= ReceiveTimeOut)
  {
    Serial.println("CANOpen EPOS4 respond time out.. ");
    return false;
  }

  return true;
}
bool CAN2_SendFrame(uint32_t node_id, uint32_t data_size, uint8_t* data)
{
  msg.id = node_id;
  msg.len = data_size;

  memcpy(&msg.buf[0], &data[0], data_size);
  can2.write(msg);  

  return CAN2_ReceiveFrame();
}
//////////////////  NMT command ///////////////////////
uint8_t NMT_Control(epos4_t *epos4)
{
  uint8_t data[2];
  uint32_t node_id;
  
  node_id = NMT_COBID;
  data[0] = 0x00 ;                                             
  data[1] = epos4->cobid ;                                   //  NMT Command                             
  
  return CAN2_SendFrame(node_id, 0x02, data);
}
//////////////////  NMT bootup check command ///////////////////////
uint8_t NMT_Bootup()
{
  uint8_t data[2];

  Serial.println("EPOS4 CANopen check bootup message.. "); 
                                    
  for ( uint8_t i = 0; i <5 ; i++ ) {

        data[0] = NMT_Query;                                               //  NMT Command                 
        data[1] = axis1 ;    
        CAN2_SendFrame(NMT_COBID, 0x02, data);      
        data[0] = NMT_Query;                                               //  NMT Command                 
        data[1] = axis2 ;    
        CAN2_SendFrame(NMT_COBID, 0x02, data);        
        
        if ((epos4.bootup_ID1==0x701) || (epos4.bootup_ID1==0x702))
        {
            Serial.println("EPOS4 CANopen Initial OK... "); 
            Serial.print(" Found! EPOS4 ID1: 0x"); Serial.println(epos4.bootup_ID1, HEX );
            Serial.print(" Found! EPOS4 ID2: 0x"); Serial.println(epos4.bootup_ID2, HEX );
            return 1;
        }
  }

    Serial.println("Can't find EPOS4 Maxon motor in CANopen bus. "); 
  return 0;  
}
//////////////  SYNCHRONIZATION OBJECT (SYNC) /////////
////////// The Synchronization object is used to simultaneously validate the time of PDO data //////////
uint8_t Sync_message(epos4_t *epos4)
{
  uint8_t data[1];          
  uint32_t node_id;
  
  node_id = epos4->cobid;
  data[0] = 0x00;                                                                

  return CAN2_SendFrame(node_id, 0x01, data);
}
////////////// Producer Heartbeat messsage /////////
uint8_t Heartbeat_CheckMessage(epos4_t *epos4)
{
  CAN_message_t revPACKET;

  if(can2.read(revPACKET))
  {   
    Serial.print("  ID: 0x"); Serial.print(revPACKET.id, HEX );
    Serial.print(" DATA: ");
    Serial.print(revPACKET.buf[0],HEX); Serial.print(" ");
    Serial.print("  TS: "); Serial.println(revPACKET.timestamp);
  }
  return revPACKET.buf[0];
}

uint8_t CANOpen_ResetFaults(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;

  node_id = epos4->cobid;
  data[0] = SDO_Expedited_2;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(Controlword_Obj & 0xFF);                // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((Controlword_Obj>>8) & 0xFF);           // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3
  data[4] = 0x80;                                             // SDO <DATA_Byte0>     Byte4
  data[5] = 0x00;                                             // SDO <DATA_Byte1>     Byte5
  data[6] = 0x00;                                             // SDO <DATA_Byte2>     Byte6
  data[7] = 0x00;                                             // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data);                          // Test DLC = 6?
}
uint8_t CANOpen_Shutdown(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;

  node_id = epos4->cobid;
  data[0] = SDO_Expedited_2;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(Controlword_Obj & 0xFF);                // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((Controlword_Obj>>8) & 0xFF);           // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3
  data[4] = 0x06;                                             // SDO <DATA_Byte0>     Byte4
  data[5] = 0x00;                                             // SDO <DATA_Byte1>     Byte5
  data[6] = 0x00;                                             // SDO <DATA_Byte2>     Byte6
  data[7] = 0x00;                                             // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data);                               // Test DLC = 6?
}  

uint8_t CANOpen_SetOperationMode(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;

  node_id = epos4->cobid;
  data[0] = SDO_Expedited_1;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(OperationMode_Obj & 0xFF);                // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((OperationMode_Obj>>8) & 0xFF);           // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3
  data[4] = epos4->mode;                                             // SDO <DATA_Byte0>     Byte4
  data[5] = 0x00;                                             // SDO <DATA_Byte1>     Byte5
  data[6] = 0x00;                                             // SDO <DATA_Byte2>     Byte6
  data[7] = 0x00;                                             // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data);                               // Test DLC = 6?
}
uint8_t CANOpen_ReadStatusObj(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;
  int32_t Statusword = 0;

  node_id = epos4->cobid;
  data[0] = RSDO_Expedited_4;                                 // SDO <CMD>            Byte0
  data[1] = (uint8_t)(Statusword_Obj & 0xFF);                 // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((Statusword_Obj>>8) & 0xFF);            // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3
  data[4] = 0x00;                                             // SDO <DATA_Byte0>     Byte4
  data[5] = 0x00;                                             // SDO <DATA_Byte1>     Byte5
  data[6] = 0x00;                                             // SDO <DATA_Byte2>     Byte6
  data[7] = 0x00;                                             // SDO <DATA_Byte3>     Byte7

  CAN2_SendFrame(node_id,DLC, data);      

  epos4->StatusWord = ((Statusword | revPACKET.buf[7])<<24) + ((Statusword | revPACKET.buf[6])<<16)
             + ((Statusword | revPACKET.buf[5])<<8) + (Statusword | revPACKET.buf[4]);                         

  return 0;
}

uint8_t CANOpen_ReadActualVelocityObj(epos4_t *epos4)
{
  
  uint8_t data[8];
  uint32_t node_id;
  int32_t velocity = 0;

  node_id = epos4->cobid;
  data[0] = RSDO_Expedited_4;                                 // SDO <CMD>            Byte0
  data[1] = (uint8_t)(ActualVelocity_Obj & 0xFF);             // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((ActualVelocity_Obj>>8) & 0xFF);        // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3
  data[4] = 0x00;                                             // SDO <DATA_Byte0>     Byte4
  data[5] = 0x00;                                             // SDO <DATA_Byte1>     Byte5
  data[6] = 0x00;                                             // SDO <DATA_Byte2>     Byte6
  data[7] = 0x00;                                             // SDO <DATA_Byte3>     Byte7

  
  CAN2_SendFrame(node_id,DLC, data);                          

  epos4->ActualVelocity = ((velocity | revPACKET.buf[7])<<24) + ((velocity | revPACKET.buf[6])<<16)
             + ((velocity | revPACKET.buf[5])<<8) + (velocity | revPACKET.buf[4]);

  return 0;
}


uint8_t CANOpen_SwitchON(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;

  node_id = epos4->cobid;
  data[0] = SDO_Expedited_2;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(Controlword_Obj & 0xFF);                // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((Controlword_Obj>>8) & 0xFF);           // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3
  data[4] = 0x0F;                                             // SDO <DATA_Byte0>     Byte4
  data[5] = 0x00;                                             // SDO <DATA_Byte1>     Byte5
  data[6] = 0x00;                                             // SDO <DATA_Byte2>     Byte6
  data[7] = 0x00;                                             // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data);                               // Test DLC = 6?
}
uint8_t CANOpen_SetProfileAcceleration(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;
  int32_t ProfileAccel;

  node_id = epos4->cobid;
  ProfileAccel = epos4->ProfileAcceleration;
  data[0] = SDO_Expedited_4;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(ProfileAcceleration_Obj & 0xFF);             // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((ProfileAcceleration_Obj>>8) & 0xFF);        // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3

  data[4] = (uint8_t)(ProfileAccel & 0xFF);                       // SDO <DATA_Byte0>     Byte4
  data[5] = (uint8_t)((ProfileAccel>>8) & 0xFF);                  // SDO <DATA_Byte1>     Byte5
  data[6] = (uint8_t)((ProfileAccel>>16) & 0xFF);                 // SDO <DATA_Byte2>     Byte6
  data[7] = (uint8_t)((ProfileAccel>>24) & 0xFF);                 // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data); 
}
uint8_t CANOpen_SetProfileDeceleration(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;
  int32_t ProfileDecel;

  node_id = epos4->cobid;
  ProfileDecel = epos4->ProfileAcceleration;
  data[0] = SDO_Expedited_4;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(ProfileDeceleration_Obj & 0xFF);             // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((ProfileDeceleration_Obj>>8) & 0xFF);        // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3

  data[4] = (uint8_t)(ProfileDecel & 0xFF);                       // SDO <DATA_Byte0>     Byte4
  data[5] = (uint8_t)((ProfileDecel>>8) & 0xFF);                  // SDO <DATA_Byte1>     Byte5
  data[6] = (uint8_t)((ProfileDecel>>16) & 0xFF);                 // SDO <DATA_Byte2>     Byte6
  data[7] = (uint8_t)((ProfileDecel>>24) & 0xFF);                 // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data); 
}
uint8_t CANOpen_SetTargetVelocity(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;
  int32_t velocity;

  node_id = epos4->cobid;
  velocity = epos4->TargetVelocity;
  data[0] = SDO_Expedited_4;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(TargetVelocity_Obj & 0xFF);             // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((TargetVelocity_Obj>>8) & 0xFF);        // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3

  data[4] = (uint8_t)(velocity & 0xFF);                       // SDO <DATA_Byte0>     Byte4
  data[5] = (uint8_t)((velocity>>8) & 0xFF);                  // SDO <DATA_Byte1>     Byte5
  data[6] = (uint8_t)((velocity>>16) & 0xFF);                 // SDO <DATA_Byte2>     Byte6
  data[7] = (uint8_t)((velocity>>24) & 0xFF);                 // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data); 
}
uint8_t CANOpen_SetTargetPosition(epos4_t *epos4)
{
  uint8_t data[8];
  uint32_t node_id;
  int32_t position;

  node_id = epos4->cobid;
  position = epos4->TargetPosition;
  data[0] = SDO_Expedited_4;                                  // SDO <CMD>            Byte0
  data[1] = (uint8_t)(TargetPosition_Obj & 0xFF);             // SDO <Lowbyte_Index>  Byte1
  data[2] = (uint8_t)((TargetPosition_Obj>>8) & 0xFF);        // SDO <Highbyte_Index> Byte2
  data[3] = 0x00;                                             // SDO <SubIndex>       Byte3

  data[4] = (uint8_t)(position & 0xFF);                       // SDO <DATA_Byte0>     Byte4
  data[5] = (uint8_t)((position>>8) & 0xFF);                  // SDO <DATA_Byte1>     Byte5
  data[6] = (uint8_t)((position>>16) & 0xFF);                 // SDO <DATA_Byte2>     Byte6
  data[7] = (uint8_t)((position>>24) & 0xFF);                 // SDO <DATA_Byte3>     Byte7

  return CAN2_SendFrame(node_id,DLC, data); 
}
void CANOpen_EPOS4_Init(void)
{
  epos4.cobid = TSDO_COBID + axis1;

  CANOpen_ResetFaults(&epos4);
                                                 
  epos4.mode = PVM_MODE;                                      //  Target velocity mode     
  CANOpen_SetOperationMode(&epos4);                           
  CANOpen_SetProfileAcceleration(&epos4);  
  CANOpen_SetProfileDeceleration(&epos4); 
  CANOpen_Shutdown(&epos4);
  delay(100);
  CANOpen_SwitchON(&epos4);    
  delay(100);

  epos4.cobid = TSDO_COBID + axis2;
  CANOpen_ResetFaults(&epos4);

  epos4.mode = PVM_MODE; 
  CANOpen_SetOperationMode(&epos4);                   
  CANOpen_SetProfileAcceleration(&epos4);  
  CANOpen_SetProfileDeceleration(&epos4); 
  CANOpen_Shutdown(&epos4);
  delay(100);
  CANOpen_SwitchON(&epos4);
  delay(100);
  
}

void CANOpen_EPOS4_QuickStop(void)
{
    epos4.cobid = TSDO_COBID + axis1;
    CANOpen_Shutdown(&epos4);
    epos4.cobid = TSDO_COBID + axis2;
    CANOpen_Shutdown(&epos4);
}


uint8_t MaxonCanSpeedCntrl(float percentPwm, bool direction, uint8_t motorNo)
{

    epos4.MaxProfileVelocity = MaxVelocity;                    // Max RPM

    if (motorNo==1)
    {
      epos4.cobid = TSDO_COBID + axis1;
      if (direction)                             // Positive direction
      {
          epos4.TargetVelocity = (int32_t)(epos4.MaxProfileVelocity*percentPwm/100.0);
          Serial.print("Speed motor1: "); Serial.println(epos4.TargetVelocity, DEC );
      }
      else                                       // Negative direction
      {
          epos4.TargetVelocity = (int32_t)(-epos4.MaxProfileVelocity*percentPwm/100.0);     
          Serial.print("Speed motor1: "); Serial.println(epos4.TargetVelocity, DEC );
      }      
      CANOpen_SetTargetVelocity(&epos4);
    }
    else if (motorNo==2){
      epos4.cobid = TSDO_COBID + axis2;
      if (direction)
      {
          epos4.TargetVelocity = (int32_t)(epos4.MaxProfileVelocity*percentPwm/100.0);
          Serial.print("Speed motor2: "); Serial.println(epos4.TargetVelocity, DEC );
      }
      else
      {
          epos4.TargetVelocity = (int32_t)(-epos4.MaxProfileVelocity*percentPwm/100.0);   
          Serial.print("Speed motor2: "); Serial.println(epos4.TargetVelocity, DEC );   
      }
      CANOpen_SetTargetVelocity(&epos4);
    }
    else
    {
      return -1;
    }
  return 0;   
}
void Update_MaxonMotorSpeed(void)
{
  epos4.cobid = TSDO_COBID + axis1;
  CANOpen_SwitchON(&epos4); 
  epos4.cobid = TSDO_COBID + axis2;
  CANOpen_SwitchON(&epos4); 
}

void setup() {
 
  Serial.begin(9600);    
  pinMode(LED, OUTPUT);  
  pinMode(PWM0, OUTPUT);
  pinMode(PWM1, OUTPUT);

  JY901.startIIC();

  //analogWriteFrequency(PWM0, 1000);
  //analogWriteFrequency(PWM1, 1000);
  //analogWrite(PWM0, 50);
  //analogWrite(PWM1, 100);

  can2.begin();
  can2.setBaudRate(500000);                                   // Set CAN2 bitrate 500 Kbps
  can2.setMBFilter(ACCEPT_ALL);
  can2.distribute();
  can2.mailboxStatus();

  //Timer1.initialize(100);                     // initialize timer1, interrupt 100 us
/*
  can2.begin();
  can2.setBaudRate(500000);
  can2.setMBFilter(ACCEPT_ALL);
  can2.setMaxMB(16);
  can2.enableFIFO();
  can2.enableFIFOInterrupt();
  can2.onReceive(canSniff);
  can2.mailboxStatus();
*/
  delay(500);

  NMT_Bootup();                                 // Check EPOS4 connect to CANopen bus? 
  
  motor_pwm1 = 30.0;                            // 10%
  motor_pwm2 = 30.0;                            // 10%

}


void loop() {
       
  char incomingChar = 0;                                          // for incoming serial data
  static uint32_t LedActivity = millis();

  //can2.events();                                                  // CANOpen receiving event interrupt

  if(Serial.available() > 0){
    incomingChar = Serial.read();
    if(incomingChar == 'p'){                          
     Serial.println(String(incomingChar));
    } 
    //else if(incomingChar == 'o'){                                         
    //  Serial.println("EPOS4 CANopen quick stop maxon motor"); 
    //  CANOpen_EPOS4_QuickStop();
    //}
    else if(incomingChar == 'q'){                                         
      Serial.println("EPOS4 CANopen stop maxon motor"); 
      MaxonCanSpeedCntrl(0,DIR_POS,axis1);
      MaxonCanSpeedCntrl(0,DIR_POS,axis2);
      Update_MaxonMotorSpeed();
    }
    else if(incomingChar == 'm'){                          
      Serial.println("EPOS4 Read statusword"); 
      epos4.cobid = TSDO_COBID + axis1;
      CANOpen_ReadStatusObj(&epos4); 
      Serial.print("Statusword axis1: "); Serial.println(epos4.StatusWord, HEX );
      epos4.cobid = TSDO_COBID + axis2;
      CANOpen_ReadStatusObj(&epos4); 
      Serial.print("Statusword axis2: "); Serial.println(epos4.StatusWord, HEX );
    }
    else if(incomingChar == 'r'){                          
      Serial.println("EPOS4 Read Velocity"); 
      epos4.cobid = TSDO_COBID + axis1;
      CANOpen_ReadActualVelocityObj(&epos4); 
      Serial.println("Velocity axis1: " + String(epos4.ActualVelocity)+ " rpm ");
      epos4.cobid = TSDO_COBID + axis2;
      CANOpen_ReadActualVelocityObj(&epos4); 
      Serial.println("Velocity axis2: " + String(epos4.ActualVelocity)+ " rpm ");
    }
    else if(incomingChar == 't'){                          
      Serial.println("EPOS4 CANopen Init. maxon motor "); 
      CANOpen_EPOS4_Init(); 
    }
    else if(incomingChar == 'w'){                          
      Serial.println("EPOS4 CANopen start maxon motor forward "); 
      MaxonCanSpeedCntrl(motor_pwm1,DIR_NEG,axis1);
      MaxonCanSpeedCntrl(motor_pwm2,DIR_POS,axis2);
      Update_MaxonMotorSpeed();
      delay(500);
    }
    else if(incomingChar == 's'){                          
      Serial.println("EPOS4 CANopen start maxon motor backward "); 
      MaxonCanSpeedCntrl(motor_pwm1,DIR_POS,axis1);
      MaxonCanSpeedCntrl(motor_pwm2,DIR_NEG,axis2);
      Update_MaxonMotorSpeed();
      delay(500);
    }
    else if(incomingChar == 'a'){                          
      Serial.println("EPOS4 CANopen start maxon motor forward "); 
      MaxonCanSpeedCntrl(motor_pwm1,DIR_POS,axis1);
      MaxonCanSpeedCntrl(motor_pwm2,DIR_POS,axis2);
      Update_MaxonMotorSpeed();
      delay(500);
    }
    else if(incomingChar == 'd'){                          
      Serial.println("EPOS4 CANopen start maxon motor backward "); 
      MaxonCanSpeedCntrl(motor_pwm1,DIR_NEG,axis1);
      MaxonCanSpeedCntrl(motor_pwm2,DIR_NEG,axis2);
      Update_MaxonMotorSpeed();
      delay(500);
    }


    else if(incomingChar == 'u'){                                    
      Serial.println("EPOS4 CANopen left speed increasing");             // start motor left..
      motor_pwm1 = motor_pwm1 + STEP;    
      Serial.println("motor_pwm1: " + String(motor_pwm1) + "  motor_pwm2: " + String(motor_pwm2));      
      delay(500);
    }
      else if(incomingChar == 'j'){                                    
      Serial.println("EPOS4 CANopen left speed decreasing");             // start motor left..
      if (motor_pwm1>0) motor_pwm1 = motor_pwm1 - STEP;  
      Serial.println("motor_pwm1: " + String(motor_pwm1) + "  motor_pwm2: " + String(motor_pwm2));    
      delay(500);
    }
      else if(incomingChar == 'i'){                                    
      Serial.println("EPOS4 CANopen rigiht speed increasing");             // start motor right..       
      motor_pwm2 = motor_pwm2 + STEP; 
      Serial.println("motor_pwm1: " + String(motor_pwm1) + "  motor_pwm2: " + String(motor_pwm2));      
      delay(500);
    }
      else if(incomingChar == 'k'){                                    
      Serial.println("EPOS4 CANopen right speed decreasing");             // start motor right..
      if (motor_pwm2>0) motor_pwm2 = motor_pwm2 - STEP;   
      Serial.println("motor_pwm1: " + String(motor_pwm1) + "  motor_pwm2: " + String(motor_pwm2));    
      delay(500);
    }


     else if(incomingChar == 'g'){                                    
      Serial.println(" Read IMU901C ");             // start motor right..
      Serial.println(count);
      Serial.print("Acc:");
	    Serial.print(JY901.getAccX());
	    Serial.print(" ");
	    Serial.print(JY901.getAccY());
	    Serial.print(" ");
	    Serial.print(JY901.getAccZ());
	    Serial.print("\n");

	
	    Serial.print("Gyro:");
	    Serial.print(JY901.getGyroX());
	    Serial.print(" ");
	    Serial.print(JY901.getGyroY());
	    Serial.print(" ");
	    Serial.print(JY901.getGyroZ());
	    Serial.print("\n");
	
	    Serial.print("Angle:");
	    Serial.print(JY901.getRoll());
	    Serial.print(" ");
	    Serial.print(JY901.getPitch());
	    Serial.print(" ");
	    Serial.print(JY901.getYaw());
	    Serial.print("\n");
  
      delay(500);
    }
  
  }

  if ( millis() - LedActivity > 500 ) {
    digitalWrite(LED, !digitalRead(LED));   
    LedActivity = millis();
    count++;
  } 

}
