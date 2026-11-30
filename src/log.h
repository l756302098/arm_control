#ifndef __HYBRID_OTA_LOG_H__
#define __HYBRID_OTA_LOG_H__

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

    /* 日志级别 */
#define LOG_LEVEL_DEBUG 0
#define LOG_LEVEL_INFO  1
#define LOG_LEVEL_WARN  2
#define LOG_LEVEL_ERROR 3

/* 编译期日志级别过滤（可通过 -DLOG_LEVEL 覆盖） */
#ifndef LOG_LEVEL
#define LOG_LEVEL LOG_LEVEL_INFO
#endif

    /**
     * @brief 初始化日志系统
     * 创建 logs/aubo_replay/ 目录，打开日期及时间戳命名的日志文件。
     * 可通过 AUBO_REPLAY_LOG_DIR 环境变量指定目录。
     * @retval 0 成功，非 0 失败
     */
    int32_t log_init(void);

    /**
     * @brief 写入日志（不建议直接调用，使用 LOG_DEBUG/LOG_INFO/LOG_WARN/LOG_ERROR 宏）
     * @param level 日志级别
     * @param func  调用函数名
     * @param fmt   格式化字符串
     * @param ...   可变参数
     */
    void log_write(int level, const char *func, const char *fmt, ...);

    /**
     * @brief 关闭日志系统，释放资源
     */
    void log_deinit(void);

/* 便捷宏 */
#if LOG_LEVEL <= LOG_LEVEL_DEBUG
#define LOG_DEBUG(fmt, ...) log_write(LOG_LEVEL_DEBUG, __func__, fmt, ##__VA_ARGS__)
#else
#define LOG_DEBUG(fmt, ...) ((void)0)
#endif

#if LOG_LEVEL <= LOG_LEVEL_INFO
#define LOG_INFO(fmt, ...) log_write(LOG_LEVEL_INFO, __func__, fmt, ##__VA_ARGS__)
#else
#define LOG_INFO(fmt, ...) ((void)0)
#endif

#if LOG_LEVEL <= LOG_LEVEL_WARN
#define LOG_WARN(fmt, ...) log_write(LOG_LEVEL_WARN, __func__, fmt, ##__VA_ARGS__)
#else
#define LOG_WARN(fmt, ...) ((void)0)
#endif

#if LOG_LEVEL <= LOG_LEVEL_ERROR
#define LOG_ERROR(fmt, ...) log_write(LOG_LEVEL_ERROR, __func__, fmt, ##__VA_ARGS__)
#else
#define LOG_ERROR(fmt, ...) ((void)0)
#endif

#ifdef __cplusplus
}
#endif

#endif /* __HYBRID_OTA_LOG_H__ */
