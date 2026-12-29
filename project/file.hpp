#pragma once

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <unistd.h>

namespace sdr {

struct CloseFile {
    void operator()(FILE *file) const { std::fclose(file); }
};
using File = std::unique_ptr<FILE, CloseFile>;

class SymbolFile {
    char path[32] = "symbols.txt.XXXXXX";
    File file;
public:
    SymbolFile() {
        const int fd = mkstemp(path);
        if (fd < 0) throw std::runtime_error("Не удалось создать файл символов");
        file.reset(fdopen(fd, "w"));
        if (!file) {
            close(fd);
            std::remove(path);
            throw std::runtime_error("Ошибка открытия файла символов");
        }
    }
    ~SymbolFile() { if (path[0]) std::remove(path); }
    FILE *get() const { return file.get(); }
    void save() {
        const bool error = std::ferror(get());
        if (std::fclose(file.release()) || error || std::rename(path, "symbols.txt"))
            throw std::runtime_error("Не удалось сохранить symbols.txt");
        path[0] = 0;
    }
};

}
