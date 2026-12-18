#import <AppKit/AppKit.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>

#include <string>

std::string openMacFileDialog(const std::string &title, const std::string &initialDir) {
    @autoreleasepool {
        NSOpenPanel *panel = [NSOpenPanel openPanel];
        panel.title = [NSString stringWithUTF8String:title.c_str()];
        panel.canChooseDirectories = NO;
        panel.allowsMultipleSelection = NO;
        panel.allowedContentTypes = @[[UTType typeWithFilenameExtension:@"mr"]];
        panel.directoryURL = [NSURL fileURLWithFileSystemRepresentation:initialDir.c_str()
                                                            isDirectory:YES
                                                          relativeToURL:nil];

        if ([panel runModal] != NSModalResponseOK) return {};
        const char *path = panel.URL.fileSystemRepresentation;
        return path != nullptr ? std::string(path) : std::string();
    }
}
