/*******************************************************************************
 * Copyright 2021-2024, Cypress Semiconductor Corporation (an Infineon company) or
 * an affiliate of Cypress Semiconductor Corporation.  All rights reserved.
 *
 * This software, including source code, documentation and related
 * materials ("Software") is owned by Cypress Semiconductor Corporation
 * or one of its affiliates ("Cypress") and is protected by and subject to
 * worldwide patent protection (United States and foreign),
 * United States copyright laws and international treaty provisions.
 * Therefore, you may use this Software only as provided in the license
 * agreement accompanying the software package from which you
 * obtained this Software ("EULA").
 * If no EULA applies, Cypress hereby grants you a personal, non-exclusive,
 * non-transferable license to copy, modify, and compile the Software
 * source code solely for use in connection with Cypress's
 * integrated circuit products.  Any reproduction, modification, translation,
 * compilation, or representation of this Software except as specified
 * above is prohibited without the express written permission of Cypress.
 *
 * Disclaimer: THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, NONINFRINGEMENT, IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE. Cypress
 * reserves the right to make changes to the Software without notice. Cypress
 * does not assume any liability arising out of the application or use of the
 * Software or any product or circuit described in the Software. Cypress does
 * not authorize its products for use in any products where a malfunction or
 * failure of the Cypress product may reasonably be expected to result in
 * significant property damage, injury or death ("High Risk Product"). By
 * including Cypress's product in a High Risk Product, the manufacturer
 * of such system or application assumes all risk of such use and in doing
 * so agrees to indemnify Cypress against all liability.
 *******************************************************************************/

#include "Controller.h"

void POW_Reset(MOTOR_t *motor_ptr)
{
    CTRL_VARS_t *vars_ptr = motor_ptr->vars_ptr;

    vars_ptr->S_est_filt = 0.0f;
}

RAMFUNC_BEGIN
void POW_RunObsISR1(MOTOR_t *motor_ptr)
{
    CTRL_VARS_t *vars_ptr = motor_ptr->vars_ptr;
    PARAMS_t *params_ptr = motor_ptr->params_ptr;

#if defined(CTRL_METHOD_RFO) || defined(CTRL_METHOD_SFO)
    vars_ptr->S_est = 1.5f * sqrtf(POW_TWO(vars_ptr->v_ab_cmd.alpha) + POW_TWO(vars_ptr->v_ab_cmd.beta)) * sqrtf(POW_TWO(vars_ptr->i_ab_fb.alpha) + POW_TWO(vars_ptr->i_ab_fb.beta));
#elif defined(CTRL_METHOD_TBC)
    vars_ptr->S_est = vars_ptr->v_dc * ABS(vars_ptr->i_s_fb);
#endif

    vars_ptr->S_est_filt += (vars_ptr->S_est - vars_ptr->S_est_filt) * (params_ptr->filt.pow_w0 * params_ptr->sys.samp.ts1);
}
RAMFUNC_END
