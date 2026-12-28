#include <sys/stat.h>//引入文件状态相关定义

#include <AP_Filesystem/AP_Filesystem.h>//引入ArduPilot文件系统接口
#include <AP_HAL/AP_HAL.h>//引用硬件抽象层接口

#include <skybrush/skybrush.h>//引入Skybrush编舞文件解析及轨迹计算库
#include <GCS_MAVLink/GCS.h>//引入地面站MAVLink通信接口
#include "AC_DroneShowManager.h"//引入无人机表演管理器头文件
#include "DroneShow_Constants.h"//引入无人机表演相关常量定义

extern const AP_HAL::HAL &hal;//引用外部定义的硬件抽象层对象

//判断是否已经成功加载表演数据
bool AC_DroneShowManager::loaded_show_data_successfully() const
{
    return !sb_screenplay_is_empty(&_screenplay);
    // 判断当前剧本是否为空
    // 剧本为空返回false，剧本非空返回true
}
//重新加载或者清除表演文件
//在执行这个文件操作的时候要确保电机未解锁，先判断是否需要清除然后再重新读取
bool AC_DroneShowManager::reload_or_clear_show(bool do_clear)
{
    // 如果电机已经解锁，则不允许重新加载或清除表演文件
    if (AP::motors()->armed()) { // 判断电机是否处于解锁状态
        return false;// 已经解锁，直接返回失败
    }

    if (do_clear) {// 判断是否需要清除表演文件
        if (AP::FS().unlink(SHOW_FILE)) { // 删除存储设备中的表演文件，非0表示删除失败
              // 删除文件时发生错误，检查文件是否原本就不存在
            if (errno == ENOENT) {// ENOENT表示文件或路径不存在

            } else {
                 // 其他文件删除错误
                return false;// 删除失败，退出函数
            }
        }
    }

    bool success = _load_show_file_from_storage();// 从存储设备重新加载表演文件，并保存加载结果
    _update_show_metadata_params();// 更新表演文件的元数据参数
    _update_show_config_hash();// 重新计算表演配置的哈希值

    return success;// 返回加载流程是否成功
}
// 从存储设备重新加载表演文件
//这个是不删除原有表演文件，直接加载文件
bool AC_DroneShowManager::reload_show_from_storage()
{
    return reload_or_clear_show(/* do_clear = */ false);
    // 调用重新加载函数，传入false，表示不删除原有表演文件
}
//在存储卡上创建无人机表演的专用目录，返回 true=成功或已存在，false=失败
//创建目录操作
bool AC_DroneShowManager::_create_show_directory()
{
    // AP::FS().mkdir() apparently needs lots of free memory, see:
    // https://github.com/ArduPilot/ardupilot/issues/16103
    //mkdir() 需要较多空闲内存，所以必须趁启动早期内存还充足时调用
    // 不是函数调用！宏声明一个 ExpectDelay 局部对象，
    //告诉调度器“接下来可能耗时≤3秒”，期间自动喂狗、不判定为主循环卡死；
    //函数结束时该对象析构，自动取消标记

    EXPECT_DELAY_MS(3000);
    // 告诉调度器接下来的操作预计可能耗时3000毫秒
    // 此处不会主动延时3秒

    // 调文件系统创建目录：SITL 下路径是 ./collmot，
    //硬件上是 /COLLMOT；返回值 <0 表示失败
    if (AP::FS().mkdir(HAL_BOARD_COLLMOT_DIRECTORY) < 0) {// mkdir 失败后检查 errno：EEXIST 表示目录已经存在
        // 调用文件系统接口创建表演文件目录
        // HAL_BOARD_COLLMOT_DIRECTORY为板级配置定义的目录路径
        // 返回值小于0表示创建失败


        if (errno == EEXIST) {// EEXIST表示目录或同名对象已经存在
            // Directory already exists, this is okay
        } else {// 其他错误：没有 SD 卡、未挂载、路径非法等
            hal.console->printf(
                "Failed to create directory %s: %s (code %d)\n",
                 HAL_BOARD_COLLMOT_DIRECTORY, strerror(errno), errno
            );// 输出创建失败的目录、错误说明和错误码
              // 需要创建的目录路径
              // 将错误码转换成可读的错误描述
              // 文件系统返回的错误码
            return false;
        }
    }

    return true;// 创建成功或者目录已经存在
}
// 从存储设备中加载无人机表演文件
//对无人机文件进行解析
/*
1.清除上一次加载的表演数据
2.检查表演文件是否存在以及文件大小是否合法
3.为整个表演文件动态分配内存
4.打开文件并将整个表演文件读取到内存
5.检查文件是否完整读取
6.解析编舞文件中的轨迹、灯光、偏航和事件数据
7.解析像素网格数据和调色盘
8.解析表演文件的元数据
9.重新计算轨迹属性并检查轨迹的合理性
10.处理表演场景、场景持续时间以及事件时间戳
11.保存解析成功的表演数据
12.统一释放资源并返回加载结果
*/
/*
- _screenplay：存储整个表演内容。
- _main_show_scene：存储主要表演场景。
- _show_controller：控制表演进行到哪里。
- _trajectory_stats：记录表演轨迹的统计结果
*/
bool AC_DroneShowManager::_load_show_file_from_storage()
{
    int fd = -1;// 文件描述符，初始化为-1，表示文件尚未打开
    int retval;// 保存文件操作或者解析函数的返回值
    struct stat stat_data;// 定义文件属性结构体，保存文件大小、块大小等信息
    uint8_t *show_data, *write_ptr, *end_ptr;
    // show_data：表演文件数据缓冲区首地址
    // write_ptr：当前数据写入位置
    // end_ptr：缓冲区末尾之后的地址
    ssize_t to_read, actually_read;
    // to_read：本次计划读取的字节数
    // actually_read：本次实际读取的字节数
    bool success = false;

    // ============================================================
    // 第一步：清除上一次加载的表演数据
    // ============================================================
    sb_screenplay_clear(&_screenplay);// 清空之前加载的表演剧本
    sb_screenplay_scene_clear_contents(&_main_show_scene);// 清除主表演场景中的内容
    sb_show_metadata_clear(&_show_metadata); // 清除之前表演文件的元数据
    sb_show_controller_notify_screenplay_changed(&_show_controller);// 通知表演控制器当前剧本已经发生变化，使旧的缓存数据失效
    sb_show_controller_update_time_msec(&_show_controller, 0);// 将表演控制器的时间轴重置到0毫秒
    _invalidate_projected_wall_clock_time_at_takeoff(); // 清除之前计算的预计起飞时刻
    _pixel_grid.reset();// 重置像素网格相关数据

    if (_show_data)// 判断之前是否已经分配了表演文件的数据缓冲区
    {
        free(_show_data); // 释放旧表演文件占用的动态内存
        _show_data = nullptr;// 将指针置空，避免继续访问已经释放的内存
    }

    // ============================================================
    // 第二步：检查表演文件是否存在以及文件大小是否合法
    // ============================================================

    retval = AP::FS().stat(SHOW_FILE, &stat_data);
    // 获取SHOW_FILE对应的文件属性，并保存到stat_data结构体中
    // 此时还没有读取文件的具体内容
    if (retval != 0) {// 判断获取文件属性是否失败
        if (errno == ENOENT) {
            return true;
            // 尚未上传表演文件属于允许的情况，返回true
            // 此时并没有实际加载到表演数据
        }
        // 文件系统访问异常
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR,
                  "SHOW: File access failed");
        return false;
    }
    // 检查表演文件大小
    // 防止上传中断导致空文件进入解析流程
    if (stat_data.st_size <= 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR,
                  "SHOW: Empty show file");
        return false;
    }
    // 判断文件系统提供的读取块大小是否有效
    if (stat_data.st_blksize < 1)
    {
        stat_data.st_blksize = 4096;// 如果无效，则默认每次最多读取4096字节
    }

    // ============================================================
    // 第三步：为整个表演文件动态分配内存
    // ============================================================

    show_data = static_cast<uint8_t *>(calloc(stat_data.st_size, sizeof(uint8_t)));
    // calloc：动态申请内存，并将申请的内存初始化为0
    // stat_data.st_size：表演文件总字节数
    // sizeof(uint8_t)：每个元素占用1字节
    // static_cast<uint8_t *>：将返回的指针转换为字节指针

    if (show_data == 0) // 判断动态内存分配是否失败
    {
        // Report on GCS as well so the failure is visible without a console connection
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR,
                      "SHOW: File too large to load: %ld bytes",
                      static_cast<long int>(stat_data.st_size));
        hal.console->printf( // 输出申请内存失败时的文件大小
            "Show file too large: %ld bytes\n",
            static_cast<long int>(stat_data.st_size));// 将文件大小转换成长整型
        return false;
    }

    // 从这里开始，show_data已经申请了动态内存
    // 如果后续发生错误，需要释放这部分内存
    // 因此后续异常退出统一使用goto exit进行资源清理

    // ============================================================
    // 第四步：打开文件并将整个表演文件读取到内存
    // ============================================================
    fd = AP::FS().open(SHOW_FILE, O_RDONLY);
    // 以只读方式打开表演文件
    // SHOW_FILE：表演文件路径
    // O_RDONLY：只读模式
    // fd：打开成功后返回的文件描述符
    if (fd < 0)// 文件描述符小于0，表示打开文件失败
    {
        goto exit; // 跳转到exit标签，释放已经申请的资源
    }

    write_ptr = show_data; // 将当前写入指针指向数据缓冲区的起始地址
    end_ptr = show_data + stat_data.st_size; // 计算数据缓冲区末尾之后的地址

    while (write_ptr < end_ptr)// 当前写入位置尚未到达缓冲区末尾，继续读取
    {
        to_read = end_ptr - write_ptr;// 计算当前还剩多少字节需要读取
        if (to_read > stat_data.st_blksize)// 判断剩余数据长度是否大于文件系统的读取块大小
        {
            to_read = stat_data.st_blksize;
            // 如果剩余数据较多，则本次只读取一个数据块
        }

        if (to_read == 0) // 如果剩余数据较多，则本次只读取一个数据块
        {
            break;
        }

        actually_read = AP::FS().read(fd, write_ptr, to_read);
        // 调用文件系统读取函数
        // fd：需要读取的文件描述符
        // write_ptr：读取数据存放的内存地址
        // to_read：本次计划读取的数据长度
        // actually_read：实际读取到的数据长度
        if (actually_read < 0)// 实际读取长度小于0，表示发生读取错误
        {
            /* Error while reading */
            hal.console->printf(
                "IO error while reading show file near byte %ld, errno = %d\n",// 输出文件读取错误发生的位置以及错误码
                static_cast<long int>(write_ptr - show_data),// 当前写入地址减去缓冲区首地址，得到已经读取的字节数
                static_cast<int>(errno)// 获取文件读取失败的错误码
            );
            goto exit;
        }
        else if (actually_read == 0) // 还没有读满声明的文件长度，就已经遇到文件结束标志EOF
        {
            // 未读满声明长度就遇到 EOF，跳过解析并释放资源
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "SHOW: Incomplete show file"); // 向地面站发送错误信息，提示表演文件不完整
            goto exit;
        }
        else// 成功读取到数据
        {
            write_ptr += actually_read;
            // 将写入指针向后移动实际读取的字节数
            // 下一次读取的数据将接在本次数据后面
        }
    }


    // ============================================================
    // 第五步：检查文件是否完整读取
    // ============================================================
    if (write_ptr != end_ptr) {
        // 判断当前写入指针是否等于预期的缓冲区结束地址
        // 不相等表示实际读取长度与文件声明长度不一致
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR,
                  "SHOW: Incomplete show file");// 向地面站发送表演文件不完整的错误信息
        goto exit;
    }


    // ============================================================
    // 第六步：解析编舞文件中的轨迹、灯光、偏航和事件数据
    // ============================================================
    // 输出参数，保存解析后的表演剧本
    // 已经读取到内存中的表演文件二进制数据
    // 表演文件总字节数
    retval = static_cast<int>(
        sb_screenplay_update_from_binary_file_in_memory(&_screenplay, show_data, stat_data.st_size)
    );
    // 调用Skybrush库中的二进制表演文件解析函数
    // 从文件中提取飞行轨迹、灯光程序、偏航控制数据以及事件列表
    // 将解析函数返回的状态码转换为int类型，保存到retval

    success = retval == SB_SUCCESS;
    // 判断编舞文件是否解析成功
    // SB_SUCCESS表示解析成功
    // 解析成功时success为true，否则为false


    // ============================================================
    // 第七步：解析像素网格数据和调色板
    // ============================================================
    // 表演文件的二进制数据
    // 表演文件总长度
    success &= _pixel_grid.update_from_binary_file_in_memory(show_data, stat_data.st_size);
    // 如果表演文件包含像素网格和调色板数据，则进行解析
    // &= 表示将本次解析结果与之前的解析结果进行按位与运算
    // 两次解析均成功时，success才为true
    // 即使之前success为false，这个解析函数仍然会执行

    // ============================================================
    // 第八步：解析表演文件的元数据
    // ============================================================
    if (success)// 前面的剧本及像素网格解析成功后继续执行
    {
        // 保存解析后的表演元数据
        // 表演文件二进制数据首地址
        // 表演文件的总长度
        retval = static_cast<int>(
            sb_show_metadata_update_from_binary_file_in_memory(
                &_show_metadata, show_data, stat_data.st_size
            )
        );
        // 调用Skybrush库中的元数据解析函数
        if (retval != SB_SUCCESS && retval != SB_ENOENT)
        // SB_SUCCESS：元数据解析成功
        // SB_ENOENT：文件中不存在元数据块，允许这种情况
        // 如果两者都不是，则认为元数据解析异常
        {
            hal.console->printf("Corrupted metadata block in show file\n");// 输出错误信息，提示表演文件中的元数据块损坏
            success = false;
        }
    }

    // ============================================================
    // 第九步：重新计算轨迹属性并检查轨迹合理性
    // ============================================================

    if (success)// 判断表演文件是否解析成功
    {
        sb_show_controller_notify_screenplay_changed(&_show_controller);
        // 通知表演控制器新的表演剧本已经加载
        // 之前缓存的控制输出需要重新计算
        _invalidate_projected_wall_clock_time_at_takeoff();// 清除之前推算的起飞时刻，因为轨迹数据已经发生变化

        if (!_recalculate_trajectory_properties())// 重新计算轨迹属性，包括起飞时间、降落时间、轨迹时长、起飞位置等
        {
            hal.console->printf("Error while calculating trajectory properties\n");// 输出轨迹属性计算失败的错误信息
            success = false;
        }
        else if (!is_trajectory_plausible()) // 判断当前编舞轨迹是否合理，例如起飞和降落时间是否有效
        {
            hal.console->printf("Takeoff or landing time is invalid\n");// 输出起飞时间或者降落时间无效的错误信息
            success = false;
        }
        else// 轨迹属性计算及合理性检查均成功
        {
            hal.console->printf(
                "Loaded show: %.1fs, takeoff at %.1fs, landing at %.1fs\n",// 输出表演总时长、起飞时刻、降落时刻，保留一位小数
                _trajectory_stats.duration_sec,// 表演轨迹总时长，单位秒
                _trajectory_stats.takeoff_time_sec,// 相对于表演开始时间的起飞时刻，单位秒
                _trajectory_stats.landing_time_sec// 相对于表演开始时间的降落时刻，单位秒
            );

            uint8_t show_id[SB_SHOW_METADATA_SHOW_ID_LENGTH]; // 定义字节数组，用于保存当前表演的ID
            get_show_id(show_id);// 获取当前编舞文件对应的表演ID
            hal.console->printf(
                "Show ID: %02x%02x%02x%02x, drone index: %u\n",// 输出表演ID和当前无人机在表演中的索引
                show_id[0], show_id[1], show_id[2], show_id[3],// 将表演ID的前4个字节以十六进制格式输出
                static_cast<unsigned int>(get_drone_index_in_show())// 获取当前无人机在编队表演中的索引，并转换为无符号整数
            );
        }
    }
    else
    {
        hal.console->printf("Error while parsing show file, code: %d\n", retval);
        // 输出表演文件解析失败的信息以及当前保存的返回码
    }

    // ============================================================
    // 第十步：处理表演场景、场景持续时间以及事件时间戳
    // ============================================================
    if (success) // 文件解析和轨迹检查均成功
    {
        // 调整各个表演场景的持续时间
        // 最后一个场景需要支持动态调整持续时间
        // 例如闭合轨迹需要根据实际起飞位置进行修正时

        size_t i, num_scenes = sb_screenplay_size(&_screenplay);
        // i：场景遍历索引
        // num_scenes：获取当前剧本中包含的场景数量

        for (i = 0; i < num_scenes; i++)// 遍历剧本中的所有表演场景
        {
            // 获取剧本中第i个场景的指针
            sb_screenplay_scene_t* scene = sb_screenplay_get_scene_ptr(&_screenplay, i);

            // 如果场景存在，则获取当前场景对应的事件列表
            // 如果场景不存在，则将事件列表指针置空
            sb_event_list_t* event_list = scene ? sb_screenplay_scene_get_events(scene) : nullptr;

            // 如果场景存在，则获取当前场景对应的飞行轨迹
            // 如果场景不存在，则将轨迹指针置空
            sb_trajectory_t* trajectory = scene ? sb_screenplay_scene_get_trajectory(scene) : nullptr;
            bool is_last = (i == num_scenes - 1);// 判断当前场景是否为剧本中的最后一个场景

            if (trajectory) {// 判断当前场景是否包含飞行轨迹
                sb_screenplay_scene_set_duration_msec(scene,// 需要设置持续时间的场景
                    is_last// 判断是否为最后一个场景
                        ? static_cast<uint32_t>(_trajectory_stats.landing_time_sec * 1000.0f)
                        // 如果是最后一个场景，则使用降落时刻作为场景持续时间
                        // 将秒转换为毫秒，并转换为32位无符号整数
                        : _trajectory_stats.duration_msec
                        // 如果不是最后一个场景，则使用轨迹总时长，单位毫秒
                );
            }
            // 判断当前场景是否存在事件列表，并且烟火事件时间补偿值不为0
            if (event_list && _params.pyro_spec.time_compensation_msec != 0)
            {
                // 当前场景的事件列表
                // 指定需要调整的事件类型为烟火事件
                // 使用时间补偿参数的相反数调整事件时间戳，单位毫秒
                sb_event_list_adjust_timestamps_by_type(
                    event_list, SB_EVENT_TYPE_PYRO,
                    -_params.pyro_spec.time_compensation_msec
                );
            }
            // 如果当前场景是最后一个场景
            if (is_last) {
                // 当前表演场景
                // 设置动态持续时间标志，允许后续根据轨迹变化调整场景时长
                sb_screenplay_scene_set_flag(scene, SB_SCREENPLAY_SCENE_FLAG_DYNAMIC_DURATION);
            }
        }
    }

    // ============================================================
    // 第十一步：保存解析成功的表演数据
    // ============================================================
    if (success)// 判断整个文件加载过程是否成功
    {
        _show_data = show_data;
        // 将动态申请的表演文件数据缓冲区交给类成员变量保存
        // 后续表演执行过程中仍然可以访问这些数据

        show_data = nullptr;
        // 将局部指针置空
        // 防止后面的exit清理流程错误释放已经交给管理器的内存

        // 获取表演剧本中的第一个场景
        sb_screenplay_scene_t* first_scene = sb_screenplay_get_scene_ptr(&_screenplay, 0);
        // 判断第一个场景是否有效
        if (first_scene)
        {
            // 将第一个场景标记为主表演场景
            sb_screenplay_scene_set_tag(first_scene, SceneTag_MainShow);
            // 目标场景
            // 数据来源场景
            sb_screenplay_scene_update_contents_from(&_main_show_scene, first_scene);
        }
    }
    else// 表演文件加载或者解析失败
    {
        sb_screenplay_clear(&_screenplay); // 清除解析过程中产生的剧本数据
        sb_show_metadata_clear(&_show_metadata); // 清除解析过程中产生的元数据
    }

    _last_time_axis_config_seq_no = 0xFFFF;
    // 0xFFFF为无效的时间轴配置序列号
    // 清除之前保存的时间轴配置序列号
    // 确保地面站再次发送时间轴配置时，可以针对新剧本重新处理


    // ============================================================
    // 第十二步：统一释放资源并返回加载结果
    // ============================================================
exit:  // goto exit跳转到这里，执行资源清
    // if we still have the show data here and its ownership was not moved to the
    // class member, free it now
    if (show_data) //判断局部指针是否仍然持有表演文件保存区
    {
        free(show_data);//如果加载失败，或者内存所有权尚未交给类成员变量。则释放内存
    }


    if (fd >= 0)//判断文件是否已经成功打开
    {
        AP::FS().close(fd);//关闭文件，释放文件描述符
    }

    return success;
}
// ================================================================
// 重新计算编舞轨迹的相关属性
/*
1.初始化轨迹计算器
2.配置轨迹计算参数
3.重置表演时间轴
4.获取编舞飞行轨迹
5.执行轨迹统计计算
6.获取无人机起飞位置
7.判断轨迹是否闭合
8.修正无人机起飞时间
9.检查起降时间是否合理
10.轨迹计算异常处理
11.清除预计起飞时间缓存
*/
// ================================================================
bool AC_DroneShowManager::_recalculate_trajectory_properties()
{
    sb_trajectory_stats_calculator_t stats_calculator;// 定义轨迹统计计算器，用于分析飞行轨迹
    sb_screenplay_scene_t* scene;// 定义表演场景指针，用于获取当前表演场景
    sb_trajectory_t* trajectory;// 定义飞行轨迹指针，用于获取当前场景中的轨迹数据
    bool success = false;// 定义轨迹计算成功标志，默认计算失败

    // ==================== 1.初始化轨迹计算器 ====================
    // 传入轨迹计算器的地址
    // 初始化参数，单位毫米，具体含义需要查看函数定义
    if (sb_trajectory_stats_calculator_init(&stats_calculator, 1000.0f /* [mm] */) != SB_SUCCESS)
    {
        return false;
    }

    // 将表演轨迹总时长初始化为0秒
    _trajectory_stats.duration_sec = 0;
    // 将起飞时间和降落时间同时初始化为-1，表示时间无效
    _trajectory_stats.takeoff_time_sec = _trajectory_stats.landing_time_sec = -1;
    // 默认认为当前轨迹不是闭合轨迹
    _trajectory_is_circular = false;

    // ==================== 2.配置轨迹计算参数 ====================

     // 获取设定的起飞高度，作为轨迹计算器的最小爬升距离，单位mm
    stats_calculator.min_ascent = get_takeoff_altitude_mm();
    // 将期望下降距离设置为与最小爬升距离相同
    stats_calculator.preferred_descent = stats_calculator.min_ascent;
    // 获取无人机起飞速度，将单位从m/s转换为mm/s
    stats_calculator.takeoff_speed = get_takeoff_speed_m_sec() * 1000.0f; /* [mm/s] */
    // 获取无人机起飞加速度，将单位从m/s²转换为mm/s²
    stats_calculator.acceleration = get_takeoff_acceleration_m_ss() * 1000.0f; /* [mm/s/s] */

    // ==================== 3.重置表演时间轴 ====================
    // 将表演控制器的时间设置为0毫秒，也就是返回表演开始时刻
    if (sb_show_controller_update_time_msec(&_show_controller, 0) != SB_SUCCESS)
    {
        return false;// 表演时间轴重置失败，退出函数
    }

    // ==================== 4.获取编舞飞行轨迹 ====================
    scene = sb_show_controller_get_current_scene(&_show_controller);
    // 从表演控制器中获取当前时间对应的表演场景
    // 由于前面已经将时间设置为0，因此这里获取的是起始场景
    trajectory = scene ? sb_screenplay_scene_get_trajectory(scene) : nullptr;
    // 使用三目运算符判断场景是否存在
    // 如果scene有效，则获取该场景中的飞行轨迹
    // 如果scene为空，则将trajectory设置为空指针

    if (trajectory == nullptr)// 判断是否成功获取飞行轨迹
    {
        return false;
    }

    // ==================== 5.执行轨迹统计计算 ====================
    // 输入：轨迹统计计算器及配置参数
    // 输入：编舞文件中的飞行轨迹
    // 输出：保存计算得到的轨迹统计结果
    if (sb_trajectory_stats_calculator_run(&stats_calculator, trajectory, &_trajectory_stats) == SB_SUCCESS)
    {
        success = true;
    }
    // 销毁轨迹统计计算器，释放计算器相关资源
    // 计算结果已经保存在_trajectory_stats中
    sb_trajectory_stats_calculator_destroy(&stats_calculator);

    // ==================== 6.获取无人机起飞位置 ====================
    if (success)
    {
        // 获取轨迹起始位置的X坐标，单位mm
        _takeoff_position_mm.x = _trajectory_stats.initial_pos.x;
        // 获取轨迹起始位置的Y坐标，单位mm
        _takeoff_position_mm.y = _trajectory_stats.initial_pos.y;
        // 获取轨迹起始位置的Z坐标，单位mm
        _takeoff_position_mm.z = _trajectory_stats.initial_pos.z;

        // ==================== 7.判断轨迹是否闭合 ====================
        // 获取轨迹起点与终点在XY水平面上的距离
        // 将允许的起点与终点最大水平距离阈值从m转换为mm
        _trajectory_is_circular = (
            _trajectory_stats.start_to_end_distance_xy <=
            DEFAULT_START_END_XY_DISTANCE_THRESHOLD_METERS * 1000.0f /* [mm] */
        );

        // 如果起点与终点的水平距离小于等于阈值，则认为轨迹闭合
        // true：预计降落在起飞位置附近
        // false：预计降落在其他位置
        _trajectory_modified_for_landing = false;
        _landing_uses_main_target = true;
        // 清除轨迹已经针对降落位置进行过修正的标志
        // 后续可以根据实际起飞位置对闭合轨迹进行修正

        // ==================== 8.修正无人机起飞时间 ====================
        // 原计划起飞时间减去电机启动及升速所需要的时间
        // 提前开始起飞准备，使电机有时间达到所需转速
        _trajectory_stats.takeoff_time_sec -= get_motor_spool_up_time_sec();

        // 判断修正后的起飞时间是否早于表演开始时间
        if (_trajectory_stats.takeoff_time_sec < 0)
        {
            // 如果计算得到的起飞时间为负数，则限制为0秒
            // 防止起飞流程提前到表演开始时间之前
            _trajectory_stats.takeoff_time_sec = 0;
        }

        // ==================== 9.检查起降时间是否合理 ====================
        success = _trajectory_stats.landing_time_sec >= _trajectory_stats.takeoff_time_sec;
        // 判断降落时间是否大于等于起飞时间
        // 如果降落时间早于起飞时间，则说明轨迹时间存在异常
        // 时间合理时success为true，否则为false
    }

    // ==================== 10.轨迹计算异常处理 ====================
    if (!success)// 如果轨迹统计计算失败或者起降时间不合理
    {
        // Clear the takeoff position
        // Copy the first coordinate from the stats result
        _takeoff_position_mm.x = 0;// 清零起飞位置X坐标
        _takeoff_position_mm.y = 0;// 清零起飞位置y坐标
        _takeoff_position_mm.z = 0;// 清零起飞位置Z坐标

        // 将起飞时间和降落时间设置为无效值
        // 目的是使后续is_trajectory_plausible()检查返回false
        _trajectory_stats.landing_time_sec = _trajectory_stats.takeoff_time_sec = -1;
    }

    // ==================== 11.清除预计起飞时间缓存 ====================
    // 清除之前计算的预计实际起飞时刻
    // 因为轨迹属性已经发生变化，需要在后续重新计算
    _invalidate_projected_wall_clock_time_at_takeoff();

    // 执行到这里固定返回true
    // 轨迹最终是否有效还需要通过is_trajectory_plausible()判断
    return true;
}
