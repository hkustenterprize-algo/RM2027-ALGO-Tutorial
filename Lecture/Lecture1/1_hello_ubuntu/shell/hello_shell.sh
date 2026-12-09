#!/bin/bash
# 首行用来告诉系统用什么解释器执行，这里用的是bash，因此有两种执行办法
# 1. bash hello_shell.sh（直接指明了使用bash，那第一行就变成普通注释）
# 2. ./hello_shell.sh（这个时候系统就会先找首行看看要求用的是什么解释器）
# 第二种方法需要手动添加执行权限
g++ hello_ubuntu.cpp -o hello_ubuntu
./hello_ubuntu