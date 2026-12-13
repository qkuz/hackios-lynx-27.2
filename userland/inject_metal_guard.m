/*
 * libhakios-metal-guard.dylib: SIGSEGV/SIGBUS compiler guard for HakiosMetalDevice.
 *
 * Mali Bifrost's shader compiler (inside HakiosMetal.bundle) already installs a siglongjmp
 * guard for SIGTRAP/SIGABRT/SIGILL during compilation, but certain iOS 27 Metal shaders
 * (such as Telegram 13.5's Liquid Glass fragment shaders) can trigger a NULL dereference
 * (SIGSEGV) inside Mesa Bifrost's NIR->Bifrost backend.
 *
 * This dylib wraps HakiosMetalDevice's render/compute pipeline creation methods with a
 * thread-local SIGSEGV/SIGBUS sigsetjmp guard so a compiler crash becomes a clean NSError
 * instead of terminating the application.
 */
#import <Foundation/Foundation.h>
#include <mach-o/dyld.h>
#include <objc/runtime.h>
#include <pthread.h>
#include <setjmp.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static __thread sigjmp_buf *mg_env;
static struct sigaction mg_prev[2];
static const int mg_sigs[2] = { SIGSEGV, SIGBUS };
static pthread_once_t mg_sig_once = PTHREAD_ONCE_INIT;
static pthread_mutex_t mg_lock = PTHREAD_MUTEX_INITIALIZER;
static BOOL mg_hooked;

static void
mg_handler(int sig, siginfo_t *info, void *ctx)
{
	if (mg_env != NULL) {
		siglongjmp(*mg_env, sig);
	}
	for (int i = 0; i < 2; i++) {
		if (mg_sigs[i] != sig) {
			continue;
		}
		const struct sigaction *b = &mg_prev[i];
		if ((b->sa_flags & SA_SIGINFO) && b->sa_sigaction != NULL) {
			b->sa_sigaction(sig, info, ctx);
			return;
		}
		if (b->sa_handler != SIG_DFL && b->sa_handler != SIG_IGN && b->sa_handler != NULL) {
			b->sa_handler(sig);
			return;
		}
	}
	signal(sig, SIG_DFL);
	raise(sig);
}

static void
mg_install_signals(void)
{
	struct sigaction sa;
	memset(&sa, 0, sizeof(sa));
	sa.sa_sigaction = mg_handler;
	sa.sa_flags = SA_SIGINFO | SA_NODEFER;
	for (int i = 0; i < 2; i++) {
		sigaction(mg_sigs[i], &sa, &mg_prev[i]);
	}
}

typedef id (*render_err_fn)(id, SEL, id, NSError **);
typedef id (*render_opt_fn)(id, SEL, id, NSUInteger, id *, NSError **);
typedef id (*compute_fn_err)(id, SEL, id, NSError **);
typedef id (*compute_desc_fn)(id, SEL, id, NSUInteger, id *, NSError **);

static render_err_fn orig_render_err;
static render_opt_fn orig_render_opt;
static compute_fn_err orig_compute_fn;
static compute_desc_fn orig_compute_desc;

static NSError *
mg_error(int sig)
{
	return [NSError errorWithDomain:@"HakiosMetalGuard"
	                           code:sig
	                       userInfo:@{ NSLocalizedDescriptionKey: [NSString stringWithFormat:@"Mali shader compiler caught signal %d", sig] }];
}

static id
hooked_render_err(id self, SEL _cmd, id desc, NSError **err)
{
	pthread_once(&mg_sig_once, mg_install_signals);
	sigjmp_buf env;
	sigjmp_buf *prev = mg_env;
	mg_env = &env;
	int sig = sigsetjmp(env, 1);
	if (sig != 0) {
		mg_env = prev;
		if (err) *err = mg_error(sig);
		return nil;
	}
	id res = orig_render_err(self, _cmd, desc, err);
	mg_env = prev;
	return res;
}

static id
hooked_render_opt(id self, SEL _cmd, id desc, NSUInteger opts, id *refl, NSError **err)
{
	pthread_once(&mg_sig_once, mg_install_signals);
	sigjmp_buf env;
	sigjmp_buf *prev = mg_env;
	mg_env = &env;
	int sig = sigsetjmp(env, 1);
	if (sig != 0) {
		mg_env = prev;
		if (err) *err = mg_error(sig);
		return nil;
	}
	id res = orig_render_opt(self, _cmd, desc, opts, refl, err);
	mg_env = prev;
	return res;
}

static id
hooked_compute_fn(id self, SEL _cmd, id fn, NSError **err)
{
	pthread_once(&mg_sig_once, mg_install_signals);
	sigjmp_buf env;
	sigjmp_buf *prev = mg_env;
	mg_env = &env;
	int sig = sigsetjmp(env, 1);
	if (sig != 0) {
		mg_env = prev;
		if (err) *err = mg_error(sig);
		return nil;
	}
	id res = orig_compute_fn(self, _cmd, fn, err);
	mg_env = prev;
	return res;
}

static id
hooked_compute_desc(id self, SEL _cmd, id desc, NSUInteger opts, id *refl, NSError **err)
{
	pthread_once(&mg_sig_once, mg_install_signals);
	sigjmp_buf env;
	sigjmp_buf *prev = mg_env;
	mg_env = &env;
	int sig = sigsetjmp(env, 1);
	if (sig != 0) {
		mg_env = prev;
		if (err) *err = mg_error(sig);
		return nil;
	}
	id res = orig_compute_desc(self, _cmd, desc, opts, refl, err);
	mg_env = prev;
	return res;
}

static void
try_hook_metal(void)
{
	pthread_mutex_lock(&mg_lock);
	if (mg_hooked) {
		pthread_mutex_unlock(&mg_lock);
		return;
	}
	Class cls = objc_getClass("HakiosMetalDevice");
	if (cls == Nil) {
		pthread_mutex_unlock(&mg_lock);
		return;
	}
	Method m1 = class_getInstanceMethod(cls, sel_registerName("newRenderPipelineStateWithDescriptor:error:"));
	Method m2 = class_getInstanceMethod(cls, sel_registerName("newRenderPipelineStateWithDescriptor:options:reflection:error:"));
	Method m3 = class_getInstanceMethod(cls, sel_registerName("newComputePipelineStateWithFunction:error:"));
	Method m4 = class_getInstanceMethod(cls, sel_registerName("newComputePipelineStateWithDescriptor:options:reflection:error:"));
	if (m1) orig_render_err = (render_err_fn)method_setImplementation(m1, (IMP)hooked_render_err);
	if (m2) orig_render_opt = (render_opt_fn)method_setImplementation(m2, (IMP)hooked_render_opt);
	if (m3) orig_compute_fn = (compute_fn_err)method_setImplementation(m3, (IMP)hooked_compute_fn);
	if (m4) orig_compute_desc = (compute_desc_fn)method_setImplementation(m4, (IMP)hooked_compute_desc);
	mg_hooked = YES;
	pthread_mutex_unlock(&mg_lock);
}

static void
on_image(__unused const struct mach_header *mh, __unused intptr_t slide)
{
	if (!mg_hooked) {
		try_hook_metal();
	}
}

__attribute__((constructor))
static void
metal_guard_init(void)
{
	try_hook_metal();
	if (!mg_hooked) {
		_dyld_register_func_for_add_image(on_image);
	}
}
