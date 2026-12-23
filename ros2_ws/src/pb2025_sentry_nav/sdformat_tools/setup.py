import sys
from setuptools import setup, Command

package_name = "sdformat_tools"


class NoopSymlinkData(Command):
    """覆盖 ament 的 symlink_data 命令，什么都不做，避免重复建软链接报错。"""

    description = "no-op symlink_data for sdformat_tools"
    user_options = []  # 没有自定义命令行参数

    def initialize_options(self) -> None:
        """初始化选项（这里不需要做任何事）。"""
        pass

    def finalize_options(self) -> None:
        """参数检查/收尾（这里也不需要做任何事）。"""
        pass

    def run(self) -> None:
        """真正执行命令的地方，直接空跑。"""
        # 本来 ament 会在这里调用 os.symlink()，
        # 但我们不需要这个链接，且重复 build 会因为已存在而报错，
        # 所以留空即可。
        pass


# 1) ament_python 默认调用 `python setup.py develop`，
#    这里把它替换成 `install`，避免 setuptools 走复杂的 editable 流程。
if "develop" in sys.argv:
    idx = sys.argv.index("develop")
    sys.argv[idx] = "install"

# 2) 干掉 ament 传进来的、setup.py 不认识的参数。
unsupported_opts = ["--editable", "--build-directory", "--no-deps"]

i = 0
while i < len(sys.argv):
    arg = sys.argv[i]
    if arg in unsupported_opts:
        # 删除这个 option 本身
        sys.argv.pop(i)
        # --build-directory 后跟一个路径参数，一并删掉
        if arg == "--build-directory" and i < len(sys.argv):
            sys.argv.pop(i)
        continue
    i += 1

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    author="Zhenpeng Ge",
    author_email="zhenpeng.ge@qq.com",
    keywords=["ROS"],
    classifiers=[
        "Intended Audience :: Developers",
        "License :: OSI Approved :: Apache Software License",
        "Programming Language :: Python",
        "Topic :: Software Development",
    ],
    description="sdformat tools.",
    license="Apache License, Version 2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "xmacro4sdf = sdformat_tools.xmacro4sdf:xmacro4sdf_main",
            "sdf2urdf = sdformat_tools.sdf2urdf:sdf2urdf_main",
        ]
    },
    # 3) 用我们自定义的 NoopSymlinkData 覆盖掉 ament 的 symlink_data。
    cmdclass={"symlink_data": NoopSymlinkData},
)
