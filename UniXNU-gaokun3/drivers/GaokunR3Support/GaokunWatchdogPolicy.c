// SPDX-License-Identifier: MIT
// GaokunWatchdogPolicy.c: Write /private/var/db/com.apple.xpc.launchd/disabled.plist
// after writable APFS Data mounts and before unchanged /sbin/launchd execs.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <sys/vnode.h>
#include <sys/mount.h>
#include <pexpert/pexpert.h>

static const char policy_head[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict>";
static const char policy_watchdogd[] = "<key>com.apple.watchdogd</key><true/>";
static const char policy_tail[] = "</dict></plist>\n";

#define WEBKIT_PREF_BOOL(k, value) \
    "<key>WebKitExperimental" k "</key>" value \
    "<key>WebKitInternal" k "</key>" value \
    "<key>InternalDebug" k "</key>" value

#define WEBKIT_PREF_FALSE(k) WEBKIT_PREF_BOOL(k, "<false/>")

#define WEBKIT_CPU_PREF_KEYS \
    "<key>SafariVersionForExperimentalFeatures</key><string>999.0</string>" \
    "<key>WebKit2GPUProcessForDOMRendering</key><false/>" \
    "<key>WebKitAcceleratedDrawingEnabled</key><false/>" \
    "<key>WebKitCanvasUsesAcceleratedDrawing</key><false/>" \
    WEBKIT_PREF_FALSE("UseGPUProcessForDOMRenderingEnabled") \
    WEBKIT_PREF_FALSE("UseGPUProcessForCanvasRenderingEnabled") \
    WEBKIT_PREF_FALSE("UseGPUProcessForWebGLEnabled") \
    WEBKIT_PREF_FALSE("UseGPUProcessForMediaEnabled") \
    WEBKIT_PREF_FALSE("UseCGDisplayListsForDOMRendering") \
    WEBKIT_PREF_FALSE("AcceleratedDrawingEnabled") \
    WEBKIT_PREF_FALSE("CanvasUsesAcceleratedDrawing") \
    WEBKIT_PREF_FALSE("AcceleratedFiltersEnabled") \
    WEBKIT_PREF_FALSE("WebGLUsingMetal") \
    WEBKIT_PREF_FALSE("WebGPUEnabled")

static const char global_webkit_cpu_plist[] =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict>"
    "<key>AppleLanguages</key><array><string>en</string></array>"
    "<key>AppleLocale</key><string>en_US</string>"
    "<key>CAEnableDeepFramebuffer</key><false/>"
    "<key>CAEnableFramebufferCompression</key><false/>"
    "<key>CAEnableIOSurfaceCompression</key><false/>"
    WEBKIT_CPU_PREF_KEYS
    "</dict></plist>\n";

#define SAFARI_CPU_PLIST_HEAD \
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n" \
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n" \
    "<plist version=\"1.0\"><dict>" \
    "<key>CAEnableIOSurfaceCompression</key><false/>" \
    WEBKIT_CPU_PREF_KEYS

static const char safari_cpu_plist[] = SAFARI_CPU_PLIST_HEAD "</dict></plist>\n";

static const char safari_camera_ui_plist[] =
    SAFARI_CPU_PLIST_HEAD
    "<key>WebKitCaptureVideoInGPUProcessEnabled</key><false/>"
    "<key>WebKitCaptureVideoInUIProcessEnabled</key><true/>"
    WEBKIT_PREF_FALSE("CaptureVideoInGPUProcessEnabled")
    WEBKIT_PREF_BOOL("CaptureVideoInUIProcessEnabled", "<true/>")
    "</dict></plist>\n";

volatile int gaokun_safari_camera_ui_status;

static const char lite_jobs[] =
    "com.apple.identityservicesd,com.apple.locationd,com.apple.CommCenter,"
    "com.apple.photoanalysisd,com.apple.mediaanalysisd,com.apple.mediastream.mstreamd,com.apple.icloud.searchpartyd,"
    "com.apple.findmy.findmybeaconingd,com.apple.familycircled,com.apple.financed,com.apple.softwareupdateservicesd,"
    "com.apple.ndoagent,com.apple.biomesyncd,com.apple.email.maild,com.apple.amsengagementd,com.apple.adid,com.apple.eyereliefd,"
    "com.apple.fairplayd.A2,com.apple.passd,com.apple.mobile.obliteration,com.apple.coreduetd,"
    "com.apple.PerfPowerServices,com.apple.PerfPowerServicesExtended,com.apple.perfpowermetricd,com.apple.siriinferenced,"
    "com.apple.siriknowledged,com.apple.siriactionsd,com.apple.duetexpertd,com.apple.modelcatalogd,com.apple.cameracaptured";

static char policy_buf[2048];
static char extra_jobs[200];

static int
append_job_state(const char **cursor, int disabled)
{
	const char *c = *cursor, *e = c;
	while (*e && *e != ',') {
		++e;
	}
	if (e > c) {
		if (strlcat(policy_buf, "<key>", sizeof(policy_buf)) >= sizeof(policy_buf)) {
			return EINVAL;
		}
		size_t at = strlen(policy_buf);
		if (at + (size_t)(e - c) + 1 >= sizeof(policy_buf)) {
			return EINVAL;
		}
		memcpy(policy_buf + at, c, (size_t)(e - c));
		policy_buf[at + (size_t)(e - c)] = 0;
		if (strlcat(policy_buf, disabled ? "</key><true/>" : "</key><false/>", sizeof(policy_buf)) >= sizeof(policy_buf)) {
			return EINVAL;
		}
	}
	*cursor = *e ? e + 1 : e;
	return 0;
}

static int
write_plist_file(proc_t p, uint64_t scratch, const char *path, const char *xml, uid_t uid, gid_t gid)
{
	int error = 0, fd = -1;
	int32_t result = 0;

	if ((error = copyout(path, scratch, strlen(path) + 1))) {
		goto done;
	}
	struct open_args op = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, .mode = 0644};
	if ((error = open(p, &op, &result))) {
		goto done;
	}
	fd = result;
	for (size_t sent = 0, total = strlen(xml); sent < total;) {
		size_t piece = total - sent < 0x1f0 ? total - sent : 0x1f0;
		if ((error = copyout(xml + sent, scratch + 0x200, piece))) {
			goto done;
		}
		struct write_args wr = {.fd = fd, .cbuf = scratch + 0x200, .nbyte = piece};
		user_ssize_t written = 0;
		if ((error = write(p, &wr, &written))) {
			goto done;
		}
		if (written != (user_ssize_t)piece) {
			error = EIO;
			goto done;
		}
		sent += piece;
	}
	struct fchown_args owner = {.fd = fd, .uid = (int)uid, .gid = (int)gid};
	if ((error = fchown(p, &owner, &result))) {
		goto done;
	}
	struct fchmod_args mode = {.fd = fd, .mode = 0644};
	if ((error = fchmod(p, &mode, &result))) {
		goto done;
	}
	struct fsync_args sync_args = {.fd = fd};
	if ((error = fsync(p, &sync_args, &result))) {
		goto done;
	}

done:
	if (fd >= 0) {
		struct close_args cl = {.fd = fd};
		int close_err = sys_close(p, &cl, &result);
		if (!error) {
			error = close_err;
		}
	}
	return error;
}

int
gaokun_boot_watchdog_policy(void *process, uint64_t scratch)
{
	proc_t p = (proc_t)process;
	int enabled = 0, lite = 0, bt = 0, camera_ui = 0, error = 0;
	int32_t result = 0;

	PE_parse_boot_argn("disable-watchdogd", &enabled, sizeof(enabled));
	PE_parse_boot_argn("lite", &lite, sizeof(lite));
	PE_parse_boot_argn("gaokun-bt", &bt, sizeof(bt));
	PE_parse_boot_argn("cam-ui", &camera_ui, sizeof(camera_ui));
	if (!PE_parse_boot_argn("disable-jobs", extra_jobs, sizeof(extra_jobs))) {
		extra_jobs[0] = 0;
	}
	extra_jobs[sizeof(extra_jobs) - 1] = 0;
	if (enabled != 1) {
		enabled = 0;
	}
	if (lite != 1 && lite != 2) {
		lite = 0;
	}
	for (const char *c = extra_jobs; *c; ++c) {
		if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') ||
		    (*c >= '0' && *c <= '9') || *c == '.' || *c == '-' || *c == ',')) {
			return EINVAL;
		}
	}
	if (!enabled && !lite && !extra_jobs[0]) {
		return 0;
	}

	policy_buf[0] = 0;
	strlcat(policy_buf, policy_head, sizeof(policy_buf));
	if (enabled) {
		strlcat(policy_buf, policy_watchdogd, sizeof(policy_buf));
	}
	if (lite) {
		for (const char *c = lite_jobs; *c;) {
			if ((error = append_job_state(&c, 1))) {
				return error;
			}
		}
		if (bt != 1) {
			const char *bt_job = "com.apple.bluetoothd";
			if ((error = append_job_state(&bt_job, 1))) {
				return error;
			}
		}
	}
	for (const char *c = extra_jobs; *c;) {
		if ((error = append_job_state(&c, 1))) {
			return error;
		}
	}
	strlcat(policy_buf, policy_tail, sizeof(policy_buf));

	const char *directory = "/private/var/db/com.apple.xpc.launchd";
	const char *path = "/private/var/db/com.apple.xpc.launchd/disabled.plist";
	if ((error = copyout(directory, scratch, strlen(directory) + 1))) {
		goto out;
	}
	struct mkdir_args md = {.path = scratch, .mode = 0755};
	error = mkdir(p, &md, &result);
	if (error && error != EEXIST) {
		goto out;
	}
	error = write_plist_file(p, scratch, path, policy_buf, 0, 0);

out:
	if (!error) {
		const char *marker = "/private/var/db/com.apple.xpc.launchd/disabled.migrated";
		error = copyout(marker, scratch, strlen(marker) + 1);
		if (!error) {
			struct open_args mark = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, .mode = 0644};
			error = open(p, &mark, &result);
			if (!error) {
				struct close_args cl = {.fd = result};
				error = sys_close(p, &cl, &result);
			} else if (error == EEXIST) {
				error = 0;
			}
		}
	}
	if (!error) {
		int gp_err = write_plist_file(
		    p, scratch, "/private/var/mobile/Library/Preferences/.GlobalPreferences.plist",
		    global_webkit_cpu_plist, 501, 501);
		int sf_err = write_plist_file(
		    p, scratch, "/private/var/mobile/Library/Preferences/com.apple.mobilesafari.plist",
		    camera_ui == 1 ? safari_camera_ui_plist : safari_cpu_plist, 501, 501);
		if (camera_ui == 1) {
			gaokun_safari_camera_ui_status = sf_err ? -sf_err : 1;
		}
		printf("GaokunR3: webkit cpu prefs written (global=%d safari=%d cam-ui=%d)\n",
		    gp_err, sf_err, gaokun_safari_camera_ui_status);
	}
	printf("GaokunR3: launchd policy written (disable-watchdogd=%d lite=%d bt=%d len=%lu err=%d)\n",
	    enabled, lite, bt, (unsigned long)strlen(policy_buf), error);
	return error;
}

int
gaokun_query_var_free_mb(int *total_mb)
{
	*total_mb = -1;
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	int err = vnode_lookup("/private/var", VNODE_LOOKUP_NOFOLLOW, &vp, ctx);
	if (err || !vp) {
		return err ? -err : -1;
	}
	mount_t mp = vnode_mount(vp);
	int free_mb = -2;
	if (mp) {
		(void)vfs_update_vfsstat(mp, ctx, VFS_KERNEL_EVENT);
		struct vfsstatfs *sfs = vfs_statfs(mp);
		if (sfs && sfs->f_bsize) {
			*total_mb = (int)(((uint64_t)sfs->f_blocks * sfs->f_bsize) >> 20);
			uint64_t bytes = (uint64_t)sfs->f_bavail * (uint64_t)sfs->f_bsize;
			free_mb = (int)(bytes >> 20);
		}
	}
	vnode_put(vp);
	return free_mb;
}
