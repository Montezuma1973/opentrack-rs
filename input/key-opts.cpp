#include "key-opts.hpp"

key_opts::key_opts(options::bundle b, const QString& name, const QString& default_keycode) :
    keycode(b, QString("keycode-%1").arg(name), default_keycode),
    guid(b, QString("guid-%1").arg(name), ""),
    button(b, QString("button-%1").arg(name), -1)
{}
