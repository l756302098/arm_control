#include "log.h"

#include <dirent.h>
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

/* 日志存储路径 */
#define DEFAULT_LOG_DIR "logs/aubo_replay"

static const char *log_dir(void)
{
    const char *configured = getenv("AUBO_REPLAY_LOG_DIR");
    return (configured != NULL && configured[0] != '\0') ? configured : DEFAULT_LOG_DIR;
}

/* 日志文件句柄 */
static FILE *g_log_file = NULL;

/* 日志文件路径 */
static char g_log_path[256] = {0};

/* 线程互斥锁 */
static pthread_mutex_t g_log_mutex = PTHREAD_MUTEX_INITIALIZER;

/* 日志初始化标记（避免重复初始化） */
static int32_t g_log_initialized = 0;

/* 日志已关闭标记（deinit 后不再自动创建新文件，回退到 stderr） */
static int32_t g_log_shutdown = 0;

/**
 * @brief 递归创建目录（类似 mkdir -p）
 * @param path  目录路径
 * @param mode  权限
 * @retval 0 成功，-1 失败
 */
static int mkdir_p(const char *path, mode_t mode)
{
    char buf[256];
    size_t len = strlen(path);

    if (len >= sizeof(buf))
    {
        return -1;
    }

    strcpy(buf, path);

    /* 从根目录开始逐级创建 */
    for (size_t i = 1; i < len; i++)
    {
        if (buf[i] == '/')
        {
            buf[i] = '\0';
            struct stat st;
            if (stat(buf, &st) == -1)
            {
                if (mkdir(buf, mode) != 0)
                {
                    return -1;
                }
            }
            buf[i] = '/';
        }
    }

    /* 创建最后一级目录 */
    struct stat st;
    if (stat(buf, &st) == -1)
    {
        if (mkdir(buf, mode) != 0)
        {
            return -1;
        }
    }

    return 0;
}

static const char *level_to_string(int level)
{
    switch (level)
    {
    case LOG_LEVEL_DEBUG:
        return "DEBUG";
    case LOG_LEVEL_INFO:
        return "INFO";
    case LOG_LEVEL_WARN:
        return "WARN";
    case LOG_LEVEL_ERROR:
        return "ERROR";
    default:
        return "UNKN";
    }
}

/**
 * @brief 清理 LOG_DIR 中修改时间超过 30 天的 .log 文件
 */
static void log_cleanup_old(void)
{
    DIR *dir = opendir(log_dir());
    if (dir == NULL)
    {
        return;
    }

    time_t     now = time(NULL);
    time_t     cutoff = now - 30 * 24 * 3600;

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL)
    {
        const char *name = entry->d_name;
        size_t      len = strlen(name);

        /* 只处理 .log 后缀的文件 */
        if (len < 5 || strcmp(name + len - 4, ".log") != 0)
        {
            continue;
        }

        char full_path[512];
        snprintf(full_path, sizeof(full_path), "%s/%s", log_dir(), name);

        struct stat st;
        if (stat(full_path, &st) != 0)
        {
            continue;
        }

        if (st.st_mtime < cutoff)
        {
            if (unlink(full_path) == 0)
            {
                fprintf(stderr, "[LOG] Removed old log: %s\n", full_path);
            }
        }
    }

    closedir(dir);
}

int32_t log_init(void)
{
    pthread_mutex_lock(&g_log_mutex);

    if (g_log_initialized)
    {
        pthread_mutex_unlock(&g_log_mutex);
        return 0;
    }

    /* 创建日志目录 */
    if (mkdir_p(log_dir(), 0755) != 0)
    {
        fprintf(stderr, "[LOG] Failed to create %s directory: %s\n", log_dir(), strerror(errno));
        g_log_file = stderr;
        g_log_initialized = 1;
        pthread_mutex_unlock(&g_log_mutex);
        return -1;
    }

    /* 生成日志文件名: /var/hybrid_log/ota/YY-MM-DD.<timestamp>.log */
    time_t     now = time(NULL);
    struct tm  tm_buf;
    localtime_r(&now, &tm_buf);

    char date_str[16];
    strftime(date_str, sizeof(date_str), "%y-%m-%d", &tm_buf);

    snprintf(g_log_path, sizeof(g_log_path), "%s/%s.%ld.log", log_dir(), date_str, (long)now);

    /* 打开日志文件 */
    g_log_file = fopen(g_log_path, "a");
    if (g_log_file == NULL)
    {
        fprintf(stderr, "[LOG] Failed to open log file %s: %s, falling back to stderr\n", g_log_path, strerror(errno));
        g_log_file = stderr;
    }

    g_log_initialized = 1;
    g_log_shutdown = 0;
    pthread_mutex_unlock(&g_log_mutex);

    /* 清理一个月以前的旧日志 */
    log_cleanup_old();

    /* 写入启动标记 */
    LOG_INFO("=== Log started, pid=%d ===", (int)getpid());

    return (g_log_file == stderr) ? -1 : 0;
}

void log_write(int level, const char *func, const char *fmt, ...)
{
    pthread_mutex_lock(&g_log_mutex);

    /* 若已 shutdown，回退到 stderr，不再自动创建新日志文件 */
    if (g_log_shutdown)
    {
        g_log_file = stderr;
    }
    /* 若未初始化则自动初始化 */
    else if (!g_log_initialized)
    {
        pthread_mutex_unlock(&g_log_mutex);
        log_init();
        pthread_mutex_lock(&g_log_mutex);
    }

    if (g_log_file == NULL)
    {
        pthread_mutex_unlock(&g_log_mutex);
        return;
    }

    /* 获取当前时间戳 */
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm_buf;
    localtime_r(&ts.tv_sec, &tm_buf);

    /* 格式化: [LEVEL] [HH:MM:SS.ms] [function] message */
    fprintf(g_log_file, "[%s] [%02d:%02d:%02d.%03ld] [%s] ",
            level_to_string(level),
            tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec,
            ts.tv_nsec / 1000000,
            func ? func : "(null)");

    va_list args;
    va_start(args, fmt);
    vfprintf(g_log_file, fmt, args);
    va_end(args);

    fprintf(g_log_file, "\n");
    fflush(g_log_file);

    pthread_mutex_unlock(&g_log_mutex);
}

void log_deinit(void)
{
    pthread_mutex_lock(&g_log_mutex);

    if (!g_log_initialized)
    {
        pthread_mutex_unlock(&g_log_mutex);
        return;
    }

    /* 直接写入停止标记（不使用 LOG_INFO 宏以避免递归加锁） */
    if (g_log_file != NULL)
    {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        struct tm tm_buf;
        localtime_r(&ts.tv_sec, &tm_buf);
        fprintf(g_log_file, "[INFO] [%02d:%02d:%02d.%03ld] [log_deinit] === Log stopped ===\n",
                tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec,
                ts.tv_nsec / 1000000);
        fflush(g_log_file);
    }

    if (g_log_file != NULL && g_log_file != stderr)
    {
        fclose(g_log_file);
    }

    g_log_file = NULL;
    g_log_initialized = 0;
    g_log_shutdown = 1;
    g_log_path[0] = '\0';

    pthread_mutex_unlock(&g_log_mutex);
}
