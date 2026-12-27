#pragma once
#include "../src/Single.h"
#include "../src/Commission.h"
#include "../src/Reference.h"
#if MODE==14
typedef tw::SingleCommission Unit;
#elif MODE==15
typedef tw::Commission Unit;
#elif MODE==10
typedef tw::SingleDrive Unit;
#elif MODE==6
typedef tw::Lite Unit;
#elif MODE==4
typedef tw::Calibration Unit;
#elif MODE==9
typedef tw::SingleFit Unit;
#else
typedef tw::Reference<MODE> Unit;
#endif
#if MODE==14 || MODE==10 || MODE==9
typedef tw::Length Payload;
#else
typedef tw::Profile Payload;
#endif
