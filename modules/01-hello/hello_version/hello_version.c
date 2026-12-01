// SPDX-License-Identifier: GPL-2.0
#include <linux/init.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/utsname.h>	/* utsname(): the running kernel's version */
#include <linux/timekeeping.h>	/* ktime_get_seconds() */

static char *who = "World";
module_param(who, charp, 0644);
MODULE_PARM_DESC(who, "Name to greet");

static time64_t load_time;

static int __init hello_init(void)
{
	char *release = utsname()->release;
	load_time = ktime_get_seconds();
	pr_info("Hello %s. You are currently using Linux %s.\n", who, release);
	return 0;
}

static void __exit hello_exit(void)
{
	pr_info("Goodbye %s, you spent %lld seconds with me.\n", who, (long long)(ktime_get_seconds() - load_time));
}

module_init(hello_init);
module_exit(hello_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Greet with the running kernel version");
