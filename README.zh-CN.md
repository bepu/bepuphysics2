# bepuphysics v2
[English](README.md) | 简体中文

<p align="center">
<a href="https://www.youtube.com/watch?v=sfgC_eNx9M8" target="_blank"><img src="Documentation/images/youtubeLink.png" width="375" height="211" border="0" /></a>
<a href="https://www.youtube.com/watch?v=tjtwSq3u6Dg" target="_blank"><img src="Documentation/images/youtubeLink24.png" width="375" height="211" border="0" /></a></p>

这是 bepuphysics v2 库的仓库——它是 C# 3D 刚体物理引擎 [BEPUphysics v1](https://github.com/bepu/bepuphysics1) 的完全重写版本。

BepuPhysics 和 BepuUtilities 库面向 .NET 8，应当可以在任何受支持的平台上运行。演示程序 Demos.sln 默认使用 DX11；另外还有一个使用 OpenGL 的 Demos.GL.sln，应当可以在其他平台上运行。可以在命令行中（在仓库根目录下）用 `dotnet run --project Demos/Demos.csproj -c Release` 或 `dotnet run --project Demos.GL/Demos.csproj -c Release` 运行这些演示程序。

物理引擎大量使用了 `System.Numerics.Vectors` 类型，因此要想获得好的性能，你需要一个能够充分利用这些类型的编译器（例如 RyuJIT）。

要构建源码，最简单的选择是安装带有 .NET 桌面开发工作负载的较新版本 Visual Studio。Demos.sln 引用了所有相关项目。更多信息见 [Building](Documentation/Building.md)。

## 特性

- 球体、胶囊体、盒子、三角形、圆柱体和凸包
- 上述形状的复合体
- 网格（Meshes）
- [一大堆约束类型](BepuPhysics/Constraints/)
- [纽特（Newts）](Demos/Demos/NewtDemo.cs)
- 线性的和角度的连续碰撞检测
- 静止刚体极低开销的休眠状态
- 高效的场景级射线与扫掠查询
- [角色控制器示例](Demos/Demos/Characters/CharacterDemo.cs)
- 至少在一定程度上可扩展的碰撞管线，附[自定义体素碰撞体示例](Demos/Demos/CustomVoxelCollidableDemo.cs)
- 极度不地道的 API
- 超级快
- 以及一大堆其他杂七杂八的东西！

## 链接

报告 bug 请到 [issues 标签页](../../issues)。

[discussions 标签页](../../discussions) 用来……讨论。以及提问。

这里有一个 [discord 服务器](https://discord.gg/ssa2XpY)。长篇内容我会放在 GitHub 上，但如果你喜欢 discord，也可以来 discord。

[文档页面](https://docs.bepuphysics.com/)也以常规的形式提供！（如果我弄坏了文档页面，可以看[仓库里的原始版本](https://github.com/bepu/bepuphysics2/tree/master/Documentation)作为备份，或者看 [github pages](https://bepu.github.io/bepuphysics2/)，以防我刚刚把域名跳转弄坏了。）

如果你钱多得没处花，我很乐意通过 [GitHub sponsors](https://www.github.com/sponsors/RossNordby) 帮你消耗一些。请不要给我任何哪怕稍微让你心疼的金额。开发并不依赖赞助，而且我已经有相当多的钱了。

![](https://raw.githubusercontent.com/bepu/bepuphysics1/master/Documentation/images/readme/angelduck.png)
