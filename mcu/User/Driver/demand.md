参考 ~/Documents/stm32/MyBoard/User/Driver 里面的外设驱动封装, 采用一模一样的接口，为当前的 MSPM0G3507 提供适配层。
不要修改当前目录以外的文件，不要阅读无关文件。写好后在当前的Driver目录下写好readme.
封装的函数名要一模一样，具体的签名如果有STM32特异的，你就改成MSPM0中等价的。