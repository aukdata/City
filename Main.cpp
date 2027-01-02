# include "stdafx.h"
# include "src/GameApp.hpp"
# include <atomic>
# include <cstdio>
# include <cstdlib>
# include <exception>
# include <filesystem>
# include <fstream>
# include <typeinfo>

namespace
{
	/// @brief 未処理例外を記録し、既存の診断ログを次の起動で失わないよう退避する。
	[[noreturn]] void exitAfterException() noexcept
	{
		static std::atomic_flag reporting{};
		if (reporting.test_and_set()) { std::_Exit(EXIT_FAILURE); }
		try
		{
			std::string kind = "terminate without an active exception";
			std::string message;
			if (const auto exception = std::current_exception())
			{
				try { std::rethrow_exception(exception); }
				catch (const s3d::Error& error) { kind = typeid(error).name(); message = error.what().toUTF8(); }
				catch (const std::exception& error) { kind = typeid(error).name(); message = error.what(); }
				catch (...) { kind = "unknown C++ exception"; }
			}

			namespace fs = std::filesystem;
			std::error_code ec;
			const auto base = fs::path{ "reports" } / ("crash-" + DateTime::Now().format(U"yyyyMMdd-HHmmss-SSS").toUTF8());
			auto folder = base;
			bool created = fs::create_directories(folder, ec);
			for (int suffix = 2; !created && !ec; ++suffix)
			{
				folder = base.string() + "-" + std::to_string(suffix);
				created = fs::create_directory(folder, ec);
			}
			std::fprintf(stderr, "City crashed: %s: %s\n", kind.c_str(), message.c_str());
			if (created)
			{
				std::ofstream report{ folder / "diagnostics.txt", std::ios::binary };
				report << "City unhandled exception\nBuild: " << __DATE__ << ' ' << __TIME__
					<< "\nType: " << kind << "\nMessage: " << message << '\n';
				fs::copy_file("debug.log", folder / "debug.log", ec);
				report << "debug.log: " << (ec ? ec.message() : "saved") << '\n';
				report.close();
				if (report) { std::fprintf(stderr, "Crash report: %s\n", folder.string().c_str()); }
				else { std::fputs("Could not write crash diagnostics.\n", stderr); }
			}
			else { std::fprintf(stderr, "Could not create crash report folder: %s\n", ec.message().c_str()); }
		}
		catch (...) { std::fputs("Could not save the City crash report.\n", stderr); }
		std::fflush(stderr);
		std::_Exit(EXIT_FAILURE);
	}
}

void Main()
{
	const auto previousHandler = std::set_terminate(exitAfterException);
	try { GameApp::run(); }
	catch (...) { exitAfterException(); }
	std::set_terminate(previousHandler);
}
