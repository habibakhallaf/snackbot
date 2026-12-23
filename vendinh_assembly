; ===================== SnackBot - STM32F103 Blue Pill (motors + coins) - ASSEMBLY =====================
; Keil uVision (ARMASM syntax). Project: STM32F103C8, Run-Time Environment:
; CMSIS CORE + Device Startup. Keil's SystemInit sets the clock to 72 MHz,
; then the startup jumps to __main (defined below).
;
; Clock: 72 MHz. All delays + baud rate are calculated for 72 MHz.
;
; Link to ESP32 (USART1, 9600 8N1):
;   STM32 PA10 (RX) <- ESP32 GPIO25 (TX)
;   STM32 PA9  (TX) -> ESP32 GPIO26 (RX)
;
; Coin IRs (LOW when a coin passes): PB12 = 1 EGP, PB13 = 50 pt
; ESP -> STM: 'P' ping, '1'..'8' vend coil N
; STM -> ESP: 'K' got it, 'D' done, 'E' error, 'c' 1 EGP coin, 'h' 50 pt coin
;
; Register use in the main loop:
;   r6 = last1Egp (1 = HIGH/clear, 0 = LOW/coin)
;   r7 = last50Pt
;   Every function that touches r4-r8 saves and restores them.
; =======================================================================================================

        PRESERVE8
        THUMB
        AREA    |.text|, CODE, READONLY

; ---------- Addresses ----------
RCC_APB2ENR     EQU 0x40021018
GPIOA_BASE      EQU 0x40010800
GPIOB_BASE      EQU 0x40010C00
GPIOC_BASE      EQU 0x40011000
USART1_BASE     EQU 0x40013800
SYST_CSR        EQU 0xE000E010      ; SysTick control (+4 = reload, +8 = current)

; GPIO register offsets
CRL             EQU 0x00
CRH             EQU 0x04
IDR             EQU 0x08
ODR             EQU 0x0C
BSRR            EQU 0x10            ; write 1 -> pin HIGH
BRR             EQU 0x14            ; write 1 -> pin LOW

; USART register offsets
U_SR            EQU 0x00
U_DR            EQU 0x04
U_BRR           EQU 0x08
U_CR1           EQU 0x0C

; ---------- Pins (bit masks) ----------
STEP1           EQU (1<<0)          ; PA0
DIR1            EQU (1<<1)          ; PA1
STEP2           EQU (1<<2)          ; PA2
DIR2            EQU (1<<3)          ; PA3
EN1             EQU (1<<10)         ; PB10
EN2             EQU (1<<11)         ; PB11
IR_1EGP         EQU (1<<12)         ; PB12
IR_50PT         EQU (1<<13)         ; PB13
LED_PIN         EQU (1<<13)         ; PC13 (active LOW)

; ---------- Protocol bytes ----------
CMD_PING        EQU 'P'
RES_OK          EQU 'K'
RES_DONE        EQU 'D'
RES_ERR         EQU 'E'
COIN_1EGP       EQU 'c'
COIN_50PT       EQU 'h'


; =====================================================================
; __main  (= setup() + loop())
; =====================================================================
__main          PROC
                EXPORT  __main

        ; --- turn on clocks: AFIO, GPIOA, GPIOB, GPIOC, USART1 ---
                LDR     r0, =RCC_APB2ENR
                LDR     r1, [r0]
                LDR     r2, =0x401D             ; bit0 AFIO, 2 A, 3 B, 4 C, 14 USART1
                ORR     r1, r1, r2
                STR     r1, [r0]

        ; --- GPIOB: EN1/EN2 HIGH (drivers OFF), pull-ups on PB12/PB13 ---
                LDR     r0, =GPIOB_BASE
                LDR     r1, =(EN1 :OR: EN2 :OR: IR_1EGP :OR: IR_50PT)
                STR     r1, [r0, #BSRR]
                ; PB10,PB11 = output 2 MHz (0x2) ; PB12,PB13 = input pull-up (0x8)
                LDR     r1, =0x44882244
                STR     r1, [r0, #CRH]

        ; --- GPIOA: STEP/DIR pins LOW, outputs; PA9 = TX, PA10 = RX ---
                LDR     r0, =GPIOA_BASE
                MOV     r1, #(STEP1 :OR: DIR1 :OR: STEP2 :OR: DIR2)
                STR     r1, [r0, #BRR]
                LDR     r1, =0x44442222         ; PA0..PA3 output 2 MHz
                STR     r1, [r0, #CRL]
                MOV     r1, #(1<<10)
                STR     r1, [r0, #BSRR]         ; PA10 pull-UP (quiet when ESP unplugged)
                LDR     r1, =0x444448B4         ; PA9 AF push-pull 50 MHz, PA10 input pull-up
                STR     r1, [r0, #CRH]

        ; --- GPIOC: LED off (HIGH), PC13 output ---
                LDR     r0, =GPIOC_BASE
                MOV     r1, #LED_PIN
                STR     r1, [r0, #BSRR]
                LDR     r1, =0x44244444         ; PC13 output 2 MHz
                STR     r1, [r0, #CRH]

        ; --- 3 quick blinks = new code is running ---
                MOV     r4, #3
blink_loop
                BL      led_on
                MOV     r0, #150
                BL      delay_ms
                BL      led_off
                MOV     r0, #150
                BL      delay_ms
                SUBS    r4, r4, #1
                BNE     blink_loop

        ; --- USART1: 9600 baud @ 72 MHz -> 72000000/9600 = 7500 ---
                LDR     r0, =USART1_BASE
                LDR     r1, =7500               ; 72000000 / 9600 = 7500
                STR     r1, [r0, #U_BRR]
                LDR     r1, =0x200C             ; UE | TE | RE
                STR     r1, [r0, #U_CR1]

        ; --- last IR states = HIGH ---
                MOV     r6, #1
                MOV     r7, #1

; ---------------- loop() ----------------
main_loop
                BL      check_coins

                LDR     r0, =USART1_BASE
                LDR     r1, [r0, #U_SR]
                TST     r1, #0x20               ; RXNE: byte received?
                BEQ     no_cmd
                LDR     r1, [r0, #U_DR]
                AND     r1, r1, #0xFF
                CMP     r1, #13                 ; ignore '\r'
                BEQ     no_cmd
                CMP     r1, #10                 ; ignore '\n'
                BEQ     no_cmd
                MOV     r0, r1
                BL      handle_command
no_cmd
                MOV     r0, #2                  ; small pause = simple IR debounce
                BL      delay_ms
                B       main_loop
                ENDP


; =====================================================================
; move_stepper
;   r0 = STEP pin mask (GPIOA), r1 = DIR pin mask (GPIOA)
;   r2 = EN pin mask (GPIOB),   r3 = number of steps
;   r12 = 1 -> clockwise (DIR HIGH), 0 -> anticlockwise (DIR LOW)
; =====================================================================
move_stepper    PROC
                PUSH    {r4-r8, lr}
                MOV     r4, r0                  ; step
                MOV     r5, r1                  ; dir
                MOV     r6, r2                  ; en
                MOV     r7, r3                  ; steps
                MOV     r8, r12                 ; clockwise

                LDR     r0, =GPIOB_BASE
                STR     r6, [r0, #BRR]          ; EN LOW = driver ON
                MOV     r0, #5
                BL      delay_ms                ; let the driver wake up

                LDR     r0, =GPIOA_BASE
                CMP     r8, #0
                BEQ     ms_ccw
                STR     r5, [r0, #BSRR]         ; DIR HIGH = clockwise
                B       ms_dir_done
ms_ccw
                STR     r5, [r0, #BRR]          ; DIR LOW = anticlockwise
ms_dir_done
                MOV     r0, #10
                BL      delay_us

ms_loop
                CMP     r7, #0
                BEQ     ms_end
                LDR     r0, =GPIOA_BASE
                STR     r4, [r0, #BSRR]         ; STEP HIGH
                LDR     r0, =1500
                BL      delay_us
                LDR     r0, =GPIOA_BASE
                STR     r4, [r0, #BRR]          ; STEP LOW
                LDR     r0, =1500
                BL      delay_us
                SUB     r7, r7, #1
                B       ms_loop
ms_end
                LDR     r0, =GPIOB_BASE
                STR     r6, [r0, #BSRR]         ; EN HIGH = driver OFF
                POP     {r4-r8, pc}
                ENDP


; =====================================================================
; run_coil   r0 = coil number   ->   r0 = 1 dispensed, 0 not installed
; =====================================================================
run_coil        PROC
                PUSH    {r4, lr}
                CMP     r0, #1
                BEQ     coil1
                CMP     r0, #2
                BEQ     coil2
                ; case 3..8: add your other coils here
                MOV     r0, #0                  ; coil not installed -> ESP refunds
                POP     {r4, pc}
coil1
                MOV     r0, #STEP1
                MOV     r1, #DIR1
                MOV     r2, #EN1
                MOV     r3, #220
                MOV     r12, #0                 ; anticlockwise (same as your C: false)
                BL      move_stepper
                MOV     r0, #1
                POP     {r4, pc}
coil2
                MOV     r0, #STEP2
                MOV     r1, #DIR2
                MOV     r2, #EN2
                MOV     r3, #220
                MOV     r12, #1                 ; clockwise (same as your C: true)
                BL      move_stepper
                MOV     r0, #1
                POP     {r4, pc}
                ENDP


; =====================================================================
; check_coins - sends a byte when an IR goes HIGH -> LOW
;   uses r6 = last1Egp, r7 = last50Pt
; =====================================================================
check_coins     PROC
                PUSH    {r4, lr}
                LDR     r0, =GPIOB_BASE
                LDR     r4, [r0, #IDR]          ; read both IRs at once

                CMP     r6, #1                  ; was it HIGH?
                BNE     cc_50
                TST     r4, #IR_1EGP            ; is it LOW now?
                BNE     cc_50
                MOV     r0, #COIN_1EGP
                BL      coin_blink
cc_50
                CMP     r7, #1
                BNE     cc_save
                TST     r4, #IR_50PT
                BNE     cc_save
                MOV     r0, #COIN_50PT
                BL      coin_blink
cc_save
                UBFX    r6, r4, #12, #1         ; last1Egp = PB12 level
                UBFX    r7, r4, #13, #1         ; last50Pt = PB13 level
                POP     {r4, pc}
                ENDP

; send r0 to ESP + 50 ms LED flash
coin_blink      PROC
                PUSH    {r4, lr}
                BL      uart_send
                BL      led_on
                MOV     r0, #50
                BL      delay_ms
                BL      led_off
                POP     {r4, pc}
                ENDP


; =====================================================================
; handle_command   r0 = received char
; =====================================================================
handle_command  PROC
                PUSH    {r4, lr}
                MOV     r4, r0
                BL      led_on

                CMP     r4, #CMD_PING
                BNE     hc_num
                MOV     r0, #RES_OK
                BL      uart_send
                LDR     r0, =300                ; keep LED on so you can see it
                BL      delay_ms
                B       hc_end
hc_num
                CMP     r4, #'1'
                BLT     hc_err
                CMP     r4, #'8'
                BGT     hc_err
                MOV     r0, #RES_OK
                BL      uart_send
                SUB     r0, r4, #'0'
                BL      run_coil
                CMP     r0, #0
                BEQ     hc_err
                MOV     r0, #RES_DONE
                BL      uart_send
                B       hc_end
hc_err
                MOV     r0, #RES_ERR            ; unknown command / coil not installed
                BL      uart_send
hc_end
                BL      led_off
                POP     {r4, pc}
                ENDP


; =====================================================================
; Small helpers (only use r0-r2)
; =====================================================================

; uart_send: r0 = byte
uart_send       PROC
                LDR     r1, =USART1_BASE
us_wait
                LDR     r2, [r1, #U_SR]
                TST     r2, #0x80               ; TXE: ready for next byte?
                BEQ     us_wait
                STR     r0, [r1, #U_DR]
                BX      lr
                ENDP

led_on          PROC
                LDR     r1, =GPIOC_BASE
                MOV     r2, #LED_PIN
                STR     r2, [r1, #BRR]          ; LOW = on
                BX      lr
                ENDP

led_off         PROC
                LDR     r1, =GPIOC_BASE
                MOV     r2, #LED_PIN
                STR     r2, [r1, #BSRR]         ; HIGH = off
                BX      lr
                ENDP

; delay_us: r0 = microseconds (SysTick, 72 MHz -> 72 ticks per us)
delay_us        PROC
                CMP     r0, #0
                BEQ     du_done
                LDR     r1, =SYST_CSR
                MOV     r2, #72
                MUL     r0, r0, r2              ; us * 72 (72 ticks per us)
                SUB     r0, r0, #1
                STR     r0, [r1, #4]            ; reload value
                MOV     r2, #0
                STR     r2, [r1, #8]            ; clear current value
                MOV     r2, #5
                STR     r2, [r1]                ; enable, CPU clock
du_wait
                LDR     r2, [r1]
                TST     r2, #0x10000            ; COUNTFLAG
                BEQ     du_wait
                MOV     r2, #0
                STR     r2, [r1]                ; stop SysTick
du_done
                BX      lr
                ENDP

; delay_ms: r0 = milliseconds
delay_ms        PROC
                PUSH    {r4, lr}
                MOVS    r4, r0
dm_loop
                BEQ     dm_done
                LDR     r0, =1000
                BL      delay_us
                SUBS    r4, r4, #1
                B       dm_loop
dm_done
                POP     {r4, pc}
                ENDP

                ALIGN
                LTORG
                END
