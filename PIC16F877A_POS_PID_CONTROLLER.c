#include "16F877A.h"
#FUSES NOWDT, HS, NOPROTECT, NOLVP
#use delay(clock=20000000)
#bit TMR0IF = 0x0B.2
#define SH_CP    PIN_A1
#define ST_CP    PIN_A2
#define DATA_PIN PIN_D0

#define EN_A     PIN_B0
#define EN_B     PIN_B1
#define BT_UP    PIN_B2
#define BT_DOWN  PIN_B3
#define BT_MODE1 PIN_B4
#define BT_MODE2 PIN_A4
#define BT_SET   PIN_B5
#define BT_RESET PIN_A3
#define TX       PIN_C6
#define RX       PIN_C7
#define BUZZER   PIN_D2
#define FWD      PIN_C1
#define REV      PIN_C2

#define PWM_MIN_OUTPUT 8
#define MA_P     0x73
#define MA_I     0x06
#define MA_d     0x5E
#define MA_S     0x6D
#define MA_E     0x79
#define MA_MINUS 0x40
#define MA_DOT   0x80
#define MA_C     0x39

#define H_SP     1
#define H_KP     2
#define H_KI     3
#define H_KD     4
#define H_TS     5
#define H_PV     6
#define H_OUTPUT 7
#define H_ERROR  8

const int8 ma_7doan[10] =
{0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};

volatile int8 STATE = 1;
volatile int8 mode_led1 = 0;
volatile int8 mode_led2 = 0;

int8 led1_data[5];
int8 led2_data[5];

volatile signed int32 Pluse = 0;
int16 PWM_motor=0;
float SP = 360.0;
float Error = 0;
float PV = 0;
float Ts = 0.01;

float Kp = 0.045;
float Ki = 0.12;
float Kd = 0.001;
float Pre_error=0;
float I_PID=0;
float Abs_Error=0;
float P_PID=0;
float D_PID=0;
float Output_PID = 0;
int8 Noverllow=0;
int16 dem_chop = 0;
int8 trang_thai_U4 = 1;
int8 Pre_STATE=1;

void Initial()
{
   setup_adc_ports(NO_ANALOGS);

   set_tris_c(0x00);
   set_tris_b(0xFF);
   set_tris_d(0x00);
   set_tris_a(0x00);
   output_low(BUZZER);

   setup_timer_0(RTCC_internal|RTCC_DIV_4);
   set_timer0(6);
   
   setup_timer_2(T2_DIV_BY_1,249,1);
   set_pwm2_duty(0);
   setup_ccp1(CCP_PWM);
   setup_ccp2(CCP_PWM);
   
   setup_timer_1(T1_internal|T1_div_BY_2);
   set_timer1(40536); 
   
   enable_interrupts(INT_RB);
   enable_interrupts(GLOBAL);
   output_low(DATA_PIN);
   output_low(SH_CP);
   output_low(ST_CP);   
}

void Delay_Ao()
{
     int16 i;
     for (i = 0; i < 500; i++)
     {
         i=i;
     }
}

void Gui_1_Byte(int8 du_lieu)
{
   int8 j;

   for(j=0; j<8; j++)
   {
      if(bit_test(du_lieu,7))
         output_high(DATA_PIN);
      else
         output_low(DATA_PIN);

      output_low(SH_CP);
      output_high(SH_CP);

      du_lieu = du_lieu << 1;
   }
}

void Kich_Led(int8 chon_cum, int8 vi_tri, int8 ma_led)
{
   int8 scan_U5 = 0;
   int8 scan_U4 = 0;

   if(chon_cum == 1) scan_U5 = 1 << (4-vi_tri);
   if(chon_cum == 2) scan_U4 = 1 << (4-vi_tri);

   Gui_1_Byte(scan_U5);
   Gui_1_Byte(scan_U4);
   Gui_1_Byte(ma_led);

   output_low(ST_CP);
   output_high(ST_CP);
   output_low(ST_CP);
}

void Tat_Led()
{
   Gui_1_Byte(0x00);
   Gui_1_Byte(0x00);
   Gui_1_Byte(0x00);

   output_low(ST_CP);
   output_high(ST_CP);
   output_low(ST_CP);
}

void led1_on()
{
     int8 i;
     for (i=0; i<5; i++)
     {
         Kich_Led(1,i,led1_data[i]);
         Delay_Ao();
         Tat_Led();
     }
}

void led2_on()
{
     int8 i;
     for (i=0; i<5; i++)
     {
         if (STATE == 1 && trang_thai_U4 == 0)
            Kich_Led(2, i, 0x00);
         else
            Kich_Led(2, i, led2_data[i]);

         Delay_Ao();
         Tat_Led();
   }
}

void Quet_Led()
{
     
     led1_on();
     led2_on();
}

void Mau_CheDoHoat()
{
   if(STATE == 1)
   {
      led1_data[0] = 0x00;
      led1_data[1] = 0x78;
      led1_data[2] = 0x79;
      led1_data[3] = 0x6D;
      led1_data[4] = 0x78;
   }
   else
   {
      led1_data[0] = 0x3F;
      led1_data[1] = 0x73;
      led1_data[2] = 0x79;
      led1_data[3] = 0x50;
      led1_data[4] = 0x77;
   }
}

void Hien_Thi(int8 led, int8 loai, signed int16 val)
{
   int8 d[5];
   int8 i;
   int16 so;

   so = val;

   switch(loai)
   {
      case H_SP:
      case H_PV:
         if(val < 0)
         {
            so = -val;
            d[0] = MA_MINUS;
         }
         else
            d[0] = ma_7doan[(so/10000)%10];

         d[1] = ma_7doan[(so/1000)%10];
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10];
         d[4] = ma_7doan[so%10];
         break;

      case H_KP:
         d[0] = MA_P | MA_DOT;
         d[1] = ma_7doan[(so/1000)%10] | MA_DOT;
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10];
         d[4] = ma_7doan[so%10];
         break;

      case H_KI:
         d[0] = MA_I | MA_DOT;
         d[1] = ma_7doan[(so/1000)%10] | MA_DOT;
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10];
         d[4] = ma_7doan[so%10];
         break;

      case H_KD:
         d[0] = MA_d | MA_DOT;
         d[1] = ma_7doan[(so/1000)%10];
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10];
         d[4] = ma_7doan[so%10];
         break;

      case H_TS:
         d[0] = MA_S | MA_DOT;
         d[1] = ma_7doan[(so/1000)%10];
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10];
         d[4] = ma_7doan[so%10];
         break;

      case H_OUTPUT:
         if(val < 0) so = -val;

         d[0] = MA_C | MA_DOT;
         d[1] = ma_7doan[(so/1000)%10];
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10];
         d[4] = ma_7doan[so%10];
         break;

      case H_ERROR:
         if(val < 0) so = -val;

         d[0] = MA_E | MA_DOT;
         d[1] = ma_7doan[(so/1000)%10];
         d[2] = ma_7doan[(so/100)%10];
         d[3] = ma_7doan[(so/10)%10] | MA_DOT;
         d[4] = ma_7doan[so%10];
         break;
   }

   for(i=0; i<5; i++)
   {
      if(led == 1)
         led1_data[i] = d[i];
      else
         led2_data[i] = d[i];
   }
}

void Cap_Nhat_Hien_Thi()
{
   if(STATE == 1)
   {
      switch(mode_led1)
      {
         case 0: Mau_CheDoHoat(); break;
         case 1: Hien_Thi(1,H_SP,(signed int16)SP); break;
         case 2: Hien_Thi(1,H_KP,(signed int16)(Kp*1000)); break;
         case 3: Hien_Thi(1,H_KI,(signed int16)(Ki*1000)); break;
         case 4: Hien_Thi(1,H_KD,(signed int16)(Kd*1000)); break;
         case 5: Hien_Thi(1,H_TS,(signed int16)(Ts*1000)); break;
      }

      switch(mode_led2)
      {
         case 0: Hien_Thi(2,H_PV,(signed int16)PV); break;
         case 1: Hien_Thi(2,H_OUTPUT,PWM_motor); break;
         case 2: Hien_Thi(2,H_ERROR,(signed int16)(Error*10)); break;
      }
   }
   else
   {
      switch(mode_led1)
      {
         case 0: Mau_CheDoHoat(); break;
         case 1: Hien_Thi(1,H_SP,(signed int16)SP); break;
         case 2: Hien_Thi(1,H_OUTPUT,PWM_motor); break;
      }

      switch(mode_led2)
      {
         case 0: Hien_Thi(2,H_PV,(signed int16)PV); break;
         case 1: Hien_Thi(2,H_KP,(signed int16)(Kp*1000)); break;
         case 2: Hien_Thi(2,H_KI,(signed int16)(Ki*1000)); break;
         case 3: Hien_Thi(2,H_KD,(signed int16)(Kd*1000)); break;
         case 4: Hien_Thi(2,H_TS,(signed int16)(Ts*1000)); break;
         case 5: Hien_Thi(2,H_ERROR,(signed int16)(Error*10)); break;
      }
   }
}
void Display()
{
     if (TMR0IF==1)
     {
        set_timer0(6);
        Noverllow++;
        TMR0IF=0;
        if (Noverllow>=15)
        {
           if (STATE==1)
           {
              dem_chop++;
              if (dem_chop >= 20)
              {
                 dem_chop = 0;
                 trang_thai_U4 = !trang_thai_U4;
              }  
           }
           else {
              dem_chop=0;
              trang_thai_U4=1;
           }
           Cap_Nhat_Hien_Thi();
           Quet_Led();  
           Noverllow=0;
        }
     }    
}

void coi_nhannut_isr()
{
   int8 i;
   for(i = 0; i < 32; i++)
   {
      while(TMR0IF == 0);
      Display();
   }
}

void coi_nhannut_norma()
{
   int8 i;
   for(i = 0; i < 16; i++)
   {
      while(TMR0IF == 0);
      Display();
   }
}

void coi_canhbao()
{
     int8 i;
     output_high(BUZZER);   
     for (i = 0; i < 150; i++)
     {
         while(TMR0IF == 0);
         Display();
     }
      output_low(BUZZER);
}
void coi_canhbaoEEFROM()
{
     int16 i;
     output_high(BUZZER);   
     for (i = 0; i < 300; i++)
     {
         while(TMR0IF == 0);
         Display();
     }
      output_low(BUZZER);
}

#INT_RB
void ngat_portb_change()
{
     if (input(BT_SET) == 0)
     {
        STATE++;
        mode_led1 = 0;
        mode_led2 = 0;
        if (STATE > 2) STATE = 1;
     } 
    input_b();
}

void checknutnhan()
{
     if (input(BT_MODE1) == 0)
     {
        coi_nhannut_norma();
        while (input(BT_MODE1)==0) Display(); 
        if (input(BT_RESET)==0)
        {
            while (input(BT_RESET)==0) Display(); 
        } else {
            mode_led1++;
            if (STATE == 1)
            {
               if (mode_led1 > 5) mode_led1 = 0;
            }
            else
            {
               if(mode_led1 > 2) mode_led1 = 0;
            } 
        }     
     } 
     
     if (input(BT_MODE2)==0)
     {
        output_high(BUZZER);
        coi_nhannut_norma();
        while (input(BT_MODE2)==0) Display();
        mode_led2++;
        if (STATE == 1)
        {
           if(mode_led2>2) mode_led2 = 0;
        }
        else
        {
           if(mode_led2>5) mode_led2 = 0;
        }
        output_low(BUZZER);
     }
     
     if (STATE==1)
     {
        if (input(BT_UP)==0&&mode_led1>=1)
        {
           output_high(BUZZER);
           coi_nhannut_norma();
           while (input(BT_UP)==0) Display();
           switch (mode_led1) {
               case 1:
               {
                    SP=SP+36;
                    if (SP>720) 
                    {
                       SP=720;
                       coi_canhbao();
                    }   
               } break;
               case 2: Kp=Kp+0.001;break;
               case 3: Ki=Ki+0.001;break;
               case 4: Kd=Kd+0.001;break;
               case 5: Ts=Ts+0.001;break;
          } 
          output_low(BUZZER);
        }
        if (input(BT_DOWN)==0&&mode_led1>=1)
        {
           output_high(BUZZER);
           coi_nhannut_norma();
           while (input(BT_DOWN)==0) Display();
           switch (mode_led1) {
               case 1:
               {
                    SP=SP-36;
                    if (SP<-720) 
                    {
                       SP=-720;
                       coi_canhbao();
                    }   
               } break;
               case 2: Kp=Kp-0.001;break;
               case 3: Ki=Ki-0.001;break;
               case 4: Kd=Kd-0.001;break;
               case 5:   
               {   
                    Ts=Ts-0.001;
                    if (Ts<=0) 
                    {  
                       Ts=0.001;
                    }   
               }break;
           } 
          output_low(BUZZER);
        }
        
        if (input(BT_RESET)==0&&mode_led1>=1)
        {
           output_high(BUZZER);
           coi_nhannut_norma();
           while (input(BT_RESET)==0) Display();           
           switch (mode_led1) {
               case 1: SP=0; break;
               case 2: Kp=0;break;
               case 3: Ki=0;break;
               case 4: Kd=0;break;
               case 5: Ts=0;break;
          } 
          output_low(BUZZER);
        }
           
     } else {
        if (input(BT_RESET)==0)
        {
           output_high(BUZZER);
           coi_nhannut_norma();
           while (input(BT_RESET)==0) Display();  
           PV=0;
           Pluse=0;
        }        
     }     
     output_low(BUZZER);
}

#INT_EXT
void Read_encoer()
{
     if (input(PIN_B0)!=input(PIN_B1))
     {
        Pluse++;
     } else {
        Pluse--;
     }
     if (input(PIN_B0)==1) ext_int_edge(H_TO_L);
     else ext_int_edge(L_TO_H);
}

#INT_TIMER1
void PID()
{
     set_timer1(40536);
     PV=(float)(Pluse*0.9);
     Error=SP-PV;
     P_PID=Kp*Error;
     I_PID += Ki*Error*Ts;
     if (I_PID>90) I_PID=90;
     if (I_PID<-90) I_PID=-90; 
     D_PID=Kd*((Error-Pre_error)/Ts);
     Output_PID=P_PID+I_PID+D_PID;
     if (Output_PID>100) Output_PID=100;
     if (Output_PID<-100) Output_PID=-100;
     Pre_error=Error;
     PWM_motor=(float)(abs(Output_PID)*10);
     Abs_Error = Error;
     if (Abs_Error < 0) Abs_Error = -Abs_Error;
     if (Abs_Error >= 1.8 && PWM_motor < 170)
     {
         PWM_motor = 170; 
     }     
     if (Output_PID>=0) 
     {  
         set_pwm2_duty(PWM_motor);
         set_pwm1_duty(0);         
     }    
     else 
     {
         set_pwm1_duty(PWM_motor);
         set_pwm2_duty(0);
     }    
}

void main()
{
    Initial();
    while(TRUE)
    {
        checknutnhan();
        if(STATE != Pre_STATE)
        {
            if(STATE == 1)
            {
                disable_interrupts(INT_TIMER1);
                disable_interrupts(INT_EXT);

                set_pwm1_duty(0);
                set_pwm2_duty(0);

                I_PID = 0;
                Pre_error = 0;
                Output_PID = 0;
                PWM_motor = 0;
            }
            else
            {
                disable_interrupts(INT_TIMER1);
                disable_interrupts(INT_EXT);
                I_PID = 0;
                Pre_error = 0;
                Output_PID = 0;
                set_pwm1_duty(0);
                set_pwm2_duty(0);
                set_timer1(40536);
                clear_interrupt(INT_TIMER1);
                ext_int_edge(H_TO_L);
                enable_interrupts(INT_EXT);
                enable_interrupts(INT_TIMER1);
            }
            Pre_STATE = STATE;
        }
        Display();
    }
}
