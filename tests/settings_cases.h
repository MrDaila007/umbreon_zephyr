/* Runs the production parser/validator with identical host and ztest cases. */
#include "settings.h"
#include <math.h>
#include <string.h>
static void settings_invalid_cases(void)
{
	const char *bad[] = {"",
			     "KP=NaN",
			     "KI=inf",
			     "KD=-Inf",
			     "KP=1e999",
			     "KP=1e-999",
			     "ENH=999999999999999999999999999999999",
			     "ENH=2x",
			     "ENH=2.5",
			     "KP=",
			     "KP= 1",
			     "KP=1 ",
			     "KP=1,,KI=2",
			     "KP=1,",
			     ",KP=1",
			     "BOGUS=1",
			     "=1",
			     "RCW=2",
			     "WDT=-1",
			     "MSP=1499",
			     "XSP=2001",
			     "BSP=1501",
			     "BSP=999",
			     "MNP=91",
			     "XNP=89",
			     "NTP=181",
			     "TGF=0",
			     "TGF=501",
			     "LMS=9",
			     "LMS=1001",
			     "FOD=2001",
			     "WDM=0",
			     "MSP=1800",
			     "XSP=1534",
			     "KP=-1",
			     "SPD1=5.01",
			     "RCW=true",
			     "WDT=256"};
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		struct car_settings c, before;
		settings_defaults(&c);
		before = c;
		CHECK(!settings_parse(&c, bad[i]));
		CHECK(memcmp(&c, &before, sizeof(c)) == 0);
	}
}
static void settings_valid_cases(void)
{
	struct car_settings c;
	settings_defaults(&c);
	CHECK(settings_validate(&c));
	CHECK(settings_parse(&c, "MSP=1800,XSP=1900,NTP=130,XNP=140"));
	CHECK(c.min_speed == 1800 && c.max_speed == 1900 && c.neutral_point == 130);
	CHECK(settings_parse(&c, "XSP=1600,MSP=1500,XNP=120,NTP=90"));
	CHECK(settings_parse(&c, "KP=1,KP=2,RCW=0,WDT=1,WMT=1,TGF=1,LMS=1000,STK=1000,STL=1000"));
	CHECK(c.pid_kp == 2 && !c.race_cw && c.wrong_detect_mode == 1 && c.loop_ms == 1000);
	CHECK(settings_parse(&c, "MSP=1500,XSP=1500,BSP=1500,MNP=0,NTP=0,XNP=0"));
	CHECK(settings_parse(&c, "MSP=2000,XSP=2000,BSP=1000,MNP=180,NTP=180,XNP=180"));
	CHECK(settings_parse(&c, "FOD=10,SOD=2000,ENH=2000,WDM=1,LMS=10,TGF=500"));
	CHECK(settings_parse(&c, "KP=5000,KI=10000,KD=2000,SPD1=5,SPD2=0,KOP=80,KOM=5000,CKU=120"));
	CHECK(settings_parse(&c, "RBC=-1000,RDC=0,RBM=5000,RDM=0,LBM=0,LDM=5000,LFS=2,LFM=5000"));
	CHECK(settings_parse(
	    &c, "BSM=5000,BPS=5000,BFS=5,BFM=5000,WST=-10000,WDD=360,SLW=20,STK=10000,STL=0"));
}
static void settings_menu_cases(void)
{
	struct car_settings c, before;
	settings_defaults(&c);
	before = c;
	CHECK(!settings_candidate_edit(&c, offsetof(struct car_settings, min_speed), 1700));
	CHECK(!settings_candidate_edit(&c, offsetof(struct car_settings, pid_kp), NAN));
	CHECK(!settings_candidate_edit(&c, offsetof(struct car_settings, loop_ms), 10.5));
	CHECK(!settings_candidate_edit(&c, sizeof(c) + 1, 0));
	CHECK(memcmp(&c, &before, sizeof(c)) == 0);
	CHECK(
	    settings_candidate_edit(&c, offsetof(struct car_settings, tach_glitch_filter_us), 25));
	CHECK(settings_candidate_edit(&c, offsetof(struct car_settings, wrong_detect_mode), 1));
	CHECK(c.tach_glitch_filter_us == 25 && c.wrong_detect_mode == 1);
}
