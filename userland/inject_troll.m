/*
 * libhakios-troll.dylib: TrollStore iOS 27 compatibility shim (Error 173 + Error 181).
 *
 * 1. Error 173 (ldid lookup): TrollStore 2.1.x locates its own bundle via
 *    +[MCMAppContainer containerWithIdentifier:@"com.opa334.TrollStore" createIfNecessary:NO ...].
 *    When pre-installed as a system app under /Applications/TrollStore.app, that returns nil.
 *    We return a stand-in container pointing to /Applications (or /var/jb/Applications).
 *
 * 2. Error 181 (LaunchServices registration): iOS 27 removed
 *    -[LSApplicationWorkspace registerApplicationDictionary:] (and unregisterApplication:).
 *    When the legacy method returns NO, we serialize the registration dictionary to a temp
 *    plist and delegate to /hakios/bin/lsreg, which carries
 *    com.apple.private.coreservices.can-register-install-results and invokes
 *    -[LSApplicationWorkspace registerContainerizedApplicationWithInfoDictionaries:...].
 */
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <errno.h>
#include <mach-o/dyld.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

static void
say(const char *fmt, ...)
{
	char buf[256];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n > (int)sizeof(buf) - 1) {
		n = (int)sizeof(buf) - 1;
	}
	if (n > 0) {
		(void)write(2, buf, (size_t)n);
	}
}

static BOOL
run_lsreg(const char *action, const char *arg)
{
	const char *helper = "/hakios/bin/lsreg";
	if (access(helper, X_OK) != 0) {
		say("hakios: troll: %s missing\n", helper);
		return NO;
	}
	char *argv[] = { (char *)helper, (char *)action, (char *)arg, NULL };
	pid_t pid = 0;
	int err = posix_spawn(&pid, helper, NULL, NULL, argv, environ);
	if (err != 0) {
		say("hakios: troll: posix_spawn(%s) failed: %d\n", helper, err);
		return NO;
	}
	int status = 0;
	while (waitpid(pid, &status, 0) < 0) {
		if (errno != EINTR) {
			return NO;
		}
	}
	return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

@interface HakiosTrollContainer : NSObject
@property (nonatomic, strong) NSURL *url;
@property (nonatomic, copy) NSString *identifier;
@end

@implementation HakiosTrollContainer
@end

typedef id (*mcm_container_fn)(id, SEL, NSString *, BOOL, BOOL *, NSError **);
typedef BOOL (*ls_reg_dict_fn)(id, SEL, NSDictionary *);
typedef BOOL (*ls_unreg_url_fn)(id, SEL, NSURL *);

static mcm_container_fn orig_container_with_id;
static ls_reg_dict_fn orig_reg_dict;
static ls_unreg_url_fn orig_unreg_url;
static Class mcm_app_container_cls;
static pthread_mutex_t hook_lock = PTHREAD_MUTEX_INITIALIZER;
static BOOL mcm_hooked;
static BOOL ls_hooked;

static NSString *
find_trollstore_parent(void)
{
	if (access("/Applications/TrollStore.app/ldid", X_OK) == 0 ||
	    access("/Applications/TrollStore.app/Info.plist", R_OK) == 0) {
		return @"/Applications";
	}
	if (access("/var/jb/Applications/TrollStore.app/ldid", X_OK) == 0 ||
	    access("/var/jb/Applications/TrollStore.app/Info.plist", R_OK) == 0) {
		return @"/var/jb/Applications";
	}
	return nil;
}

static id
hooked_container_with_id(id self, SEL _cmd, NSString *identifier, BOOL createIfNecessary, BOOL *existed, NSError **error)
{
	id res = orig_container_with_id ? orig_container_with_id(self, _cmd, identifier, createIfNecessary, existed, error) : nil;

	if (res != nil) {
		return res;
	}
	if (!createIfNecessary && mcm_app_container_cls != Nil && self == (id)mcm_app_container_cls &&
	    [identifier isKindOfClass:[NSString class]] && [identifier isEqualToString:@"com.opa334.TrollStore"]) {
		NSString *parent = find_trollstore_parent();
		if (parent != nil) {
			HakiosTrollContainer *fake = [[HakiosTrollContainer alloc] init];
			fake.url = [NSURL fileURLWithPath:parent isDirectory:YES];
			fake.identifier = @"com.opa334.TrollStore";
			if (existed != NULL) {
				*existed = YES;
			}
			if (error != NULL) {
				*error = nil;
			}
			static BOOL logged;
			if (!logged) {
				logged = YES;
				say("hakios: troll: MCMAppContainer(%s) -> %s/TrollStore.app\n",
				    identifier.UTF8String, parent.UTF8String);
			}
			return fake;
		}
	}
	return nil;
}

static BOOL
hooked_register_dict(id self, SEL _cmd, NSDictionary *dict)
{
	if (orig_reg_dict && orig_reg_dict(self, _cmd, dict)) {
		return YES;
	}
	if (![dict isKindOfClass:[NSDictionary class]]) {
		return NO;
	}
	NSError *err = nil;
	NSData *plistData = [NSPropertyListSerialization dataWithPropertyList:dict
	                                                               format:NSPropertyListBinaryFormat_v1_0
	                                                              options:0
	                                                                error:&err];
	if (!plistData) {
		say("hakios: troll: failed to serialize reg dict: %s\n", err ? err.description.UTF8String : "nil");
		return NO;
	}
	char tmpl[] = "/var/tmp/lsreg.XXXXXX";
	int fd = mkstemp(tmpl);
	if (fd < 0) {
		return NO;
	}
	const uint8_t *bytes = plistData.bytes;
	size_t left = plistData.length;
	BOOL wrote = YES;
	while (left > 0) {
		ssize_t n = write(fd, bytes, left);
		if (n <= 0) {
			wrote = NO;
			break;
		}
		bytes += n;
		left -= (size_t)n;
	}
	close(fd);
	if (!wrote) {
		unlink(tmpl);
		return NO;
	}
	BOOL ok = run_lsreg("register", tmpl);
	unlink(tmpl);
	say("hakios: troll: lsreg register %s -> %s\n",
	    [dict[@"CFBundleIdentifier"] isKindOfClass:[NSString class]] ? ((NSString *)dict[@"CFBundleIdentifier"]).UTF8String : "?",
	    ok ? "OK" : "FAIL");
	return ok;
}

static BOOL
hooked_unregister_url(id self, SEL _cmd, NSURL *url)
{
	if (orig_unreg_url && orig_unreg_url(self, _cmd, url)) {
		return YES;
	}
	if (![url isKindOfClass:[NSURL class]]) {
		return NO;
	}
	NSURL *infoURL = [url URLByAppendingPathComponent:@"Info.plist"];
	NSDictionary *info = [NSDictionary dictionaryWithContentsOfURL:infoURL];
	NSString *bid = info[@"CFBundleIdentifier"];
	if (![bid isKindOfClass:[NSString class]] || bid.length == 0) {
		return NO;
	}
	BOOL ok = run_lsreg("unregister", bid.UTF8String);
	say("hakios: troll: lsreg unregister %s -> %s\n", bid.UTF8String, ok ? "OK" : "FAIL");
	return ok;
}

static void
try_install_hooks(void)
{
	pthread_mutex_lock(&hook_lock);
	if (!mcm_hooked) {
		Class cls = objc_getClass("MCMAppContainer");
		if (cls != Nil) {
			SEL sel = sel_registerName("containerWithIdentifier:createIfNecessary:existed:error:");
			Method m = class_getClassMethod(cls, sel);
			if (m != NULL) {
				mcm_app_container_cls = cls;
				orig_container_with_id = (mcm_container_fn)method_setImplementation(m, (IMP)hooked_container_with_id);
				mcm_hooked = YES;
				say("hakios: troll: hooked +[MCMAppContainer containerWithIdentifier:...] (pid %d)\n", (int)getpid());
			}
		}
	}
	if (!ls_hooked) {
		Class ws = objc_getClass("LSApplicationWorkspace");
		if (ws != Nil) {
			Method m1 = class_getInstanceMethod(ws, sel_registerName("registerApplicationDictionary:"));
			if (m1 != NULL) {
				orig_reg_dict = (ls_reg_dict_fn)method_setImplementation(m1, (IMP)hooked_register_dict);
			}
			Method m2 = class_getInstanceMethod(ws, sel_registerName("unregisterApplication:"));
			if (m2 != NULL) {
				orig_unreg_url = (ls_unreg_url_fn)method_setImplementation(m2, (IMP)hooked_unregister_url);
			}
			if (m1 != NULL || m2 != NULL) {
				ls_hooked = YES;
				say("hakios: troll: hooked LSApplicationWorkspace register/unregister (pid %d)\n", (int)getpid());
			}
		}
	}
	pthread_mutex_unlock(&hook_lock);
}

static void
on_image_added(__unused const struct mach_header *mh, __unused intptr_t slide)
{
	if (!mcm_hooked || !ls_hooked) {
		try_install_hooks();
	}
}

__attribute__((constructor))
static void
troll_init(void)
{
	dlopen("/System/Library/PrivateFrameworks/MobileContainerManager.framework/MobileContainerManager", RTLD_LAZY);
	dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_LAZY);
	try_install_hooks();
	if (!mcm_hooked || !ls_hooked) {
		_dyld_register_func_for_add_image(on_image_added);
	}
}
