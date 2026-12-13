/*
 * /hakios/bin/lsreg: iOS 27 LaunchServices app registration helper for TrollStore.
 *
 * 1. Re-signs embedded Frameworks / .dylib Mach-O binaries with plain ad-hoc signatures
 *    via /Applications/TrollStore.app/ldid -S (replacing the inode via copy+rename so
 *    XNU drops any cached csblob). TrollStore's ChOma CoreTrust bypass rewrites framework
 *    signatures without first running ldid, which XNU 12377 rejects with EBADEXEC (85),
 *    whereas HakiOS miniamfi natively accepts clean ad-hoc signatures as platform binaries.
 *
 * 2. Registers / unregisters containerized apps using the iOS 27 LaunchServices API:
 *    -[LSApplicationWorkspace registerContainerizedApplicationWithInfoDictionaries:...]
 *    -[LSApplicationWorkspace unregisterContainerizedApplicationWithBundleIdentifier:...]
 *    (which requires com.apple.private.coreservices.can-register-install-results).
 *
 * Usage:
 *   lsreg register <binary-plist-path>
 *   lsreg unregister <bundle-id>
 */
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

static const char *
find_ldid(void)
{
	if (access("/Applications/TrollStore.app/ldid", X_OK) == 0) {
		return "/Applications/TrollStore.app/ldid";
	}
	if (access("/var/jb/Applications/TrollStore.app/ldid", X_OK) == 0) {
		return "/var/jb/Applications/TrollStore.app/ldid";
	}
	if (access("/var/jb/usr/bin/ldid", X_OK) == 0) {
		return "/var/jb/usr/bin/ldid";
	}
	return NULL;
}

static BOOL
is_macho_file(const char *path)
{
	int fd = open(path, O_RDONLY);
	if (fd < 0) {
		return NO;
	}
	uint32_t magic = 0;
	ssize_t n = read(fd, &magic, sizeof(magic));
	close(fd);
	if (n != (ssize_t)sizeof(magic)) {
		return NO;
	}
	return magic == 0xfeedfacfu || magic == 0xfeedfaceu ||
	       magic == 0xbebafecau || magic == 0xcafebabeu ||
	       magic == 0xbfbafecau || magic == 0xcafebabfu;
}

static BOOL
run_ldid_adhoc(const char *ldid, const char *path)
{
	char *argv[] = { (char *)ldid, (char *)"-S", (char *)path, NULL };
	pid_t pid = 0;
	if (posix_spawn(&pid, ldid, NULL, NULL, argv, environ) != 0) {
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

static BOOL
resign_file_fresh_inode(const char *ldid, const char *path)
{
	struct stat st;
	if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
		return NO;
	}

	/* Place temp file in same directory so rename() is atomic and replaces the inode */
	size_t plen = strlen(path);
	char *tmp = (char *)malloc(plen + 16);
	if (!tmp) {
		return NO;
	}
	snprintf(tmp, plen + 16, "%s.lsreg.%d", path, (int)getpid());

	int in_fd = open(path, O_RDONLY);
	if (in_fd < 0) {
		free(tmp);
		return NO;
	}
	int out_fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0755);
	if (out_fd < 0) {
		close(in_fd);
		free(tmp);
		return NO;
	}

	uint8_t buf[65536];
	BOOL ok = YES;
	for (;;) {
		ssize_t r = read(in_fd, buf, sizeof(buf));
		if (r == 0) {
			break;
		}
		if (r < 0) {
			if (errno == EINTR) {
				continue;
			}
			ok = NO;
			break;
		}
		ssize_t off = 0;
		while (off < r) {
			ssize_t w = write(out_fd, buf + off, (size_t)(r - off));
			if (w <= 0) {
				if (w < 0 && errno == EINTR) {
					continue;
				}
				ok = NO;
				break;
			}
			off += w;
		}
		if (!ok) {
			break;
		}
	}
	close(in_fd);
	close(out_fd);

	if (ok && run_ldid_adhoc(ldid, tmp)) {
		(void)chmod(tmp, st.st_mode & 07777);
		(void)chown(tmp, st.st_uid, st.st_gid);
		if (rename(tmp, path) == 0) {
			free(tmp);
			return YES;
		}
	}
	unlink(tmp);
	free(tmp);
	return NO;
}

static void
resign_embedded_frameworks(NSString *appPath)
{
	if (![appPath isKindOfClass:[NSString class]] || appPath.length == 0) {
		return;
	}
	const char *ldid = find_ldid();
	if (!ldid) {
		return;
	}
	NSFileManager *fm = [NSFileManager defaultManager];
	NSDirectoryEnumerator *en = [fm enumeratorAtPath:appPath];
	unsigned count = 0;
	NSString *rel;
	while ((rel = [en nextObject]) != nil) {
		/* Re-sign all Mach-O binaries under Frameworks/ or any .dylib in the bundle */
		BOOL inFrameworks = ([rel rangeOfString:@"Frameworks/"].location != NSNotFound);
		BOOL isDylib = [rel.pathExtension isEqualToString:@"dylib"];
		if (!inFrameworks && !isDylib) {
			continue;
		}
		NSString *full = [appPath stringByAppendingPathComponent:rel];
		NSDictionary *attrs = [en fileAttributes];
		if (![attrs[NSFileType] isEqualToString:NSFileTypeRegular]) {
			continue;
		}
		const char *cpath = full.fileSystemRepresentation;
		if (is_macho_file(cpath)) {
			if (resign_file_fresh_inode(ldid, cpath)) {
				count++;
			}
		}
	}
	if (count > 0) {
		fprintf(stderr, "lsreg: ad-hoc re-signed %u embedded framework/dylib binaries under %s\n",
		    count, appPath.UTF8String);
	}
}

static int
do_register(NSString *plistPath)
{
	NSError *err = nil;
	NSData *data = [NSData dataWithContentsOfFile:plistPath options:0 error:&err];
	if (!data) {
		fprintf(stderr, "lsreg: failed to read %s: %s\n", plistPath.UTF8String, err.description.UTF8String);
		return 1;
	}
	id obj = [NSPropertyListSerialization propertyListWithData:data options:NSPropertyListMutableContainers format:NULL error:&err];
	if (![obj isKindOfClass:[NSDictionary class]]) {
		fprintf(stderr, "lsreg: plist is not a dictionary: %s\n", err ? err.description.UTF8String : "invalid");
		return 1;
	}

	NSMutableDictionary *mainDict = [obj mutableCopy];
	resign_embedded_frameworks(mainDict[@"Path"]);

	NSDictionary *plugins = mainDict[@"_LSBundlePlugins"];
	if ([plugins isKindOfClass:[NSDictionary class]]) {
		[mainDict removeObjectForKey:@"_LSBundlePlugins"];
	}

	NSMutableArray *allDicts = [NSMutableArray arrayWithObject:mainDict];
	if ([plugins isKindOfClass:[NSDictionary class]]) {
		for (id key in plugins) {
			id val = plugins[key];
			if ([val isKindOfClass:[NSDictionary class]]) {
				[allDicts addObject:val];
			}
		}
	}

	dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
	Class wsCls = objc_getClass("LSApplicationWorkspace");
	id ws = wsCls ? ((id(*)(id, SEL))objc_msgSend)(wsCls, sel_registerName("defaultWorkspace")) : nil;
	Class ctxCls = objc_getClass("LSOperationRequestContext");
	id ctx = ctxCls ? [[ctxCls alloc] init] : nil;

	SEL sel = sel_registerName("registerContainerizedApplicationWithInfoDictionaries:operationUUID:requestContext:saveObserver:registrationError:");
	if (!ws || ![ws respondsToSelector:sel]) {
		fprintf(stderr, "lsreg: LSApplicationWorkspace missing modern registration selector\n");
		return 2;
	}

	err = nil;
	id res = ((id(*)(id, SEL, id, id, id, id, NSError **))objc_msgSend)(ws, sel, allDicts, [NSUUID UUID], ctx, nil, &err);
	if (res != nil) {
		return 0;
	}
	fprintf(stderr, "lsreg: full registration failed (%s); retrying app-only\n", err ? err.description.UTF8String : "nil");

	if (allDicts.count > 1) {
		err = nil;
		res = ((id(*)(id, SEL, id, id, id, id, NSError **))objc_msgSend)(ws, sel, @[mainDict], [NSUUID UUID], ctx, nil, &err);
		if (res != nil) {
			return 0;
		}
		fprintf(stderr, "lsreg: app-only registration failed (%s)\n", err ? err.description.UTF8String : "nil");
	}
	return 3;
}

static int
do_unregister(NSString *bundleID)
{
	dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
	Class wsCls = objc_getClass("LSApplicationWorkspace");
	id ws = wsCls ? ((id(*)(id, SEL))objc_msgSend)(wsCls, sel_registerName("defaultWorkspace")) : nil;
	Class ctxCls = objc_getClass("LSOperationRequestContext");
	id ctx = ctxCls ? [[ctxCls alloc] init] : nil;

	SEL sel = sel_registerName("unregisterContainerizedApplicationWithBundleIdentifier:operationUUID:unregistrationOperation:precondition:requestContext:saveObserver:unregistrationError:");
	if (!ws || ![ws respondsToSelector:sel]) {
		fprintf(stderr, "lsreg: LSApplicationWorkspace missing modern unregistration selector\n");
		return 2;
	}

	NSError *err = nil;
	BOOL ok = ((BOOL(*)(id, SEL, id, id, unsigned int, id, id, id, NSError **))objc_msgSend)(
	    ws, sel, bundleID, [NSUUID UUID], 0, nil, ctx, nil, &err);
	if (!ok) {
		fprintf(stderr, "lsreg: unregister %s failed (%s)\n", bundleID.UTF8String, err ? err.description.UTF8String : "nil");
		return 4;
	}
	return 0;
}

int
main(int argc, char **argv)
{
	@autoreleasepool {
		if (argc < 3) {
			fprintf(stderr, "usage: lsreg register <plist> | unregister <bundle-id>\n");
			return 1;
		}
		NSString *cmd = [NSString stringWithUTF8String:argv[1]];
		NSString *arg = [NSString stringWithUTF8String:argv[2]];
		if ([cmd isEqualToString:@"register"]) {
			return do_register(arg);
		}
		if ([cmd isEqualToString:@"unregister"]) {
			return do_unregister(arg);
		}
		fprintf(stderr, "lsreg: unknown command %s\n", argv[1]);
		return 1;
	}
}
