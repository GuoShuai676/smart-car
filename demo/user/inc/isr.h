#ifndef _isr_h
#define _isr_h

/* 编码器读数，在 PIT 定时器中断里更新 */
extern int16 encoder_data_1;
extern int16 encoder_data_2;
extern int16 encoder_data_3;
extern int16 encoder_data_4;

#endif
