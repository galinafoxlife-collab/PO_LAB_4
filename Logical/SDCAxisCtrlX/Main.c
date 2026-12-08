#include <bur/plctypes.h>

#ifdef _DEFAULT_INCLUDES
#include <AsDefault.h>
#endif

void init_regulators(void);

void axis_X_init(void);
void axis_Y_init(void);
void axis_Z_init(void);

void axis_X_cyclic(void);
void axis_Y_cyclic(void);
void axis_Z_cyclic(void);

void control_axis(struct FB_Regulator* reg, struct FB_Axis* ax,
                  REAL set_pos, BOOL h_pos, BOOL h_neg);

void _INIT ProgramInit(void)
{
	axis_X_init();
	axis_Y_init();
	axis_Z_init();

	init_regulators();

	axis_X.reset_error = 1;
	axis_Y.reset_error = 1;
	axis_Z.reset_error = 1;

	pwm_period = 200;
}

void _CYCLIC ProgramCyclic(void)
{
	BOOL ctrl_on;
	BOOL hand_pos;
	BOOL hand_neg;

	coil_pwm_value = coil_powered ? 32767 : 0;

	axis_X_cyclic();
	axis_Y_cyclic();
	axis_Z_cyclic();

	ctrl_on  = (Axis_X.controller.status == ncON);
	hand_pos = pos_hand_btn && !ctrl_on;
	hand_neg = neg_hand_btn && !ctrl_on;

	if (Axis_X.move.mode == ncHOMING)
		homing_active = 1;
	else if (homing_active && Axis_X.move.mode == ncOFF)
	{
		homing_active = 0;
		/*if (Axis_X.move.homing.status.ok && ctrl_on)
			ncaction((UDINT)&Axis_X, ncCONTROLLER, ncSWITCH_OFF);*/
	}

	/* выбор оси дл€ ручного управлени€ */
	axisSM.pos_btn    = pos_hand_btn;
	axisSM.neg_btn    = neg_hand_btn;
	AxisSM(&axisSM);

	/* регул€тор + ручное управление дл€ каждой оси;
	   кнопки действуют только на выбранную ось */
	control_axis(&fb_regulator_X, &axis_X, Axis_X_DrvIf.oSetPos,
		hand_pos && axisSM.state == ST_X, hand_neg && axisSM.state == ST_X);
	control_axis(&fb_regulator_Y, &axis_Y, Axis_Y_DrvIf.oSetPos,
		hand_pos && axisSM.state == ST_Y, hand_neg && axisSM.state == ST_Y);
	control_axis(&fb_regulator_Z, &axis_Z, Axis_Z_DrvIf.oSetPos,
		hand_pos && axisSM.state == ST_Z, hand_neg && axisSM.state == ST_Z);

	/* индикаци€ выбранной оси */
	ledSM.state = axisSM.state;
	LedSM(&ledSM);
}

void _EXIT ProgramExit(void)
{
}

/* обработка одной оси: ѕ»-регул€тор, ручное управление, Ў»ћ */
void control_axis(struct FB_Regulator* reg, struct FB_Axis* ax,
	REAL set_pos, BOOL h_pos, BOOL h_neg)
{
	reg->e = set_pos * 6500.0f / 32767.0f - ax->speed;
	FB_Regulator(reg);
	ax->u = reg->u;

	if (!coil_powered)
		ax->u = 0.0f;
	else if (h_pos && !ax->endswitch_a_reached)
		ax->u = 12.0f;
	else if (h_neg && !ax->endswitch_b_reached)
		ax->u = -12.0f;

	FB_Axis(ax);
	if (ax->u > -4.0f && ax->u < 4.0f) /* слишком малое напр€жение не проворачивает двигатель */
		ax->pwm_value = 0;

	if (h_pos || h_neg || !coil_powered) {
		ax->speed = 0.0f;
		reg->integrator.out = 0.0f;
		reg->iyOld = 0.0f;
	}
}

void init_regulators(void)
{
	fb_regulator_X.dt = 0.002f;
	fb_regulator_X.max_abs_value = 24;
	fb_regulator_X.k_i = 0.16f;
	fb_regulator_X.k_p = 0.0f;
	fb_regulator_X.iyOld = 0.0f;

	fb_regulator_Y.dt = 0.002f;
	fb_regulator_Y.max_abs_value = 24;
	fb_regulator_Y.k_i = 0.16f;
	fb_regulator_Y.k_p = 0.0f;
	fb_regulator_Y.iyOld = 0.0f;

	fb_regulator_Z.dt = 0.002f;
	fb_regulator_Z.max_abs_value = 24;
	fb_regulator_Z.k_i = 0.16f;
	fb_regulator_Z.k_p = 0.0f;
	fb_regulator_Z.iyOld = 0.0f;
}

void axis_X_init(void)
{
	axis_X.dt = 0.002f;

	Axis_X_HW.EncIf1_Typ = ncSDC_ENC16;
	Axis_X_HW.DiDoIf_Typ = ncSDC_DIDO;
	Axis_X_HW.DrvIf_Typ  = ncSDC_DRVSERVO16;

	strcpy(Axis_X_HW.EncIf1_Name, "Axis_X_EncIf");
	strcpy(Axis_X_HW.DrvIf_Name,  "Axis_X_DrvIf");
	strcpy(Axis_X_HW.DiDoIf_Name, "Axis_X_DiDoIf");
	Axis_X_EncIf.iEncOK = 1;
	Axis_X_DrvIf.iDrvOK = 1;
	Axis_X_DrvIf.iStatusEnable = 1;
	Axis_X_DiDoIf.iDriveReady = 1;
}

void axis_Y_init(void)
{
	axis_Y.dt = 0.002f;

	Axis_Y_HW.EncIf1_Typ = ncSDC_ENC16;
	Axis_Y_HW.DiDoIf_Typ = ncSDC_DIDO;
	Axis_Y_HW.DrvIf_Typ  = ncSDC_DRVSERVO16;

	strcpy(Axis_Y_HW.EncIf1_Name, "Axis_Y_EncIf");
	strcpy(Axis_Y_HW.DrvIf_Name,  "Axis_Y_DrvIf");
	strcpy(Axis_Y_HW.DiDoIf_Name, "Axis_Y_DiDoIf");
	Axis_Y_EncIf.iEncOK = 1;
	Axis_Y_DrvIf.iDrvOK = 1;
	Axis_Y_DrvIf.iStatusEnable = 1;
	Axis_Y_DiDoIf.iDriveReady = 1;
}

void axis_Z_init(void)
{
	axis_Z.dt = 0.002f;

	Axis_Z_HW.EncIf1_Typ = ncSDC_ENC16;
	Axis_Z_HW.DiDoIf_Typ = ncSDC_DIDO;
	Axis_Z_HW.DrvIf_Typ  = ncSDC_DRVSERVO16;

	strcpy(Axis_Z_HW.EncIf1_Name, "Axis_Z_EncIf");
	strcpy(Axis_Z_HW.DrvIf_Name,  "Axis_Z_DrvIf");
	strcpy(Axis_Z_HW.DiDoIf_Name, "Axis_Z_DiDoIf");
	Axis_Z_EncIf.iEncOK = 1;
	Axis_Z_DrvIf.iDrvOK = 1;
	Axis_Z_DrvIf.iStatusEnable = 1;
	Axis_Z_DiDoIf.iDriveReady = 1;
}

void axis_X_cyclic(void)
{
	Axis_X_EncIf.iLifeCnt++;
	Axis_X_DiDoIf.iLifeCntDriveEnable++;
	Axis_X_DiDoIf.iLifeCntDriveReady++;
	Axis_X_DiDoIf.iLifeCntNegHwEnd++;
	Axis_X_DiDoIf.iLifeCntPosHwEnd++;
	Axis_X_DiDoIf.iLifeCntReference++;
	Axis_X_DrvIf.iLifeCnt++;
	Axis_X_EncIf.iActTime = (INT)AsIOTimeCyclicStart();

	Axis_X_EncIf.iActPos = axis_X.counter;
	Axis_X_DiDoIf.iPosHwEnd = axis_X.endswitch_a_reached;
	Axis_X_DiDoIf.iNegHwEnd = axis_X.endswitch_b_reached;
	Axis_X_DiDoIf.iDriveReady = coil_powered;
}

void axis_Y_cyclic(void)
{
	Axis_Y_EncIf.iLifeCnt++;
	Axis_Y_DiDoIf.iLifeCntDriveEnable++;
	Axis_Y_DiDoIf.iLifeCntDriveReady++;
	Axis_Y_DiDoIf.iLifeCntNegHwEnd++;
	Axis_Y_DiDoIf.iLifeCntPosHwEnd++;
	Axis_Y_DiDoIf.iLifeCntReference++;
	Axis_Y_DrvIf.iLifeCnt++;
	Axis_Y_EncIf.iActTime = (INT)AsIOTimeCyclicStart();

	Axis_Y_EncIf.iActPos = axis_Y.counter;
	Axis_Y_DiDoIf.iPosHwEnd = axis_Y.endswitch_a_reached;
	Axis_Y_DiDoIf.iNegHwEnd = axis_Y.endswitch_b_reached;
	Axis_Y_DiDoIf.iDriveReady = coil_powered;
}

void axis_Z_cyclic(void)
{
	Axis_Z_EncIf.iLifeCnt++;
	Axis_Z_DiDoIf.iLifeCntDriveEnable++;
	Axis_Z_DiDoIf.iLifeCntDriveReady++;
	Axis_Z_DiDoIf.iLifeCntNegHwEnd++;
	Axis_Z_DiDoIf.iLifeCntPosHwEnd++;
	Axis_Z_DiDoIf.iLifeCntReference++;
	Axis_Z_DrvIf.iLifeCnt++;
	Axis_Z_EncIf.iActTime = (INT)AsIOTimeCyclicStart();

	Axis_Z_EncIf.iActPos = axis_Z.counter;
	Axis_Z_DiDoIf.iPosHwEnd = axis_Z.endswitch_a_reached;
	Axis_Z_DiDoIf.iNegHwEnd = axis_Z.endswitch_b_reached;
	Axis_Z_DiDoIf.iDriveReady = coil_powered;
}