#include "AC_DroneShowManager.h"

DroneShowAuthorization AC_DroneShowManager::get_authorization_scope() const  // 获取当前表演授权等级
{
    return static_cast<DroneShowAuthorization>(static_cast<int8_t>(_params.authorization));
    // 先将授权参数转换为8位有符号整数
    // 再转换为DroneShowAuthorization枚举类型并返回
}

bool AC_DroneShowManager::has_authorization() const  // 判断是否已经获得表演授权
{
    return _params.authorization != DroneShowAuthorization_Revoked;
    // 如果当前授权状态不等于已撤销授权，则返回true
    // 否则返回false
}

bool AC_DroneShowManager::has_authorization_to_start_motors() const  // 判断是否获得启动电机的授权
{
    // TODO(ntamas): add DroneShowAuthorization_Granted_Rehearsal later when we
    // add support for that
    return _params.authorization == DroneShowAuthorization_Granted_Live;
    // 只有获得正式表演授权时才返回true
    // 其他授权状态均返回false
}
