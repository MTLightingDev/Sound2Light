// Copyright (c) 2026 Proactive LLC
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "Updater.h"

#import <Cocoa/Cocoa.h>
#import <Sparkle/Sparkle.h>

static NSString* const CHECK_TITLE = @"Check for Updates…";

// The app may be running a show when an update is found by the daily check. So a window is only opened right
// after the start of the app, otherwise just the menu item changes. Nothing is installed without asking.
@interface S2LUpdaterDelegate : NSObject <SPUStandardUserDriverDelegate>
@property(strong) NSMenuItem* menuItem;
@property NSTimeInterval startTime;
@end

@implementation S2LUpdaterDelegate

- (BOOL)supportsGentleScheduledUpdateReminders
{
	return YES;
}

- (BOOL)standardUserDriverShouldHandleShowingScheduledUpdate:(SUAppcastItem*)update andInImmediateFocus:(BOOL)immediateFocus
{
	return NSProcessInfo.processInfo.systemUptime - self.startTime < 60;
}

- (void)standardUserDriverWillHandleShowingUpdate:(BOOL)handleShowingUpdate forUpdate:(SUAppcastItem*)update state:(SPUUserUpdateState*)state
{
	if (!handleShowingUpdate) {
		self.menuItem.title = [NSString stringWithFormat:@"Update to Version %@…", update.displayVersionString];
	}
}

- (void)standardUserDriverWillFinishUpdateSession
{
	self.menuItem.title = CHECK_TITLE;
}

@end

void startUpdater()
{
	static S2LUpdaterDelegate* delegate = nil;
	static SPUStandardUpdaterController* controller = nil;
	if (controller) return;

	delegate = [S2LUpdaterDelegate new];
	delegate.startTime = NSProcessInfo.processInfo.systemUptime;
	controller = [[SPUStandardUpdaterController alloc] initWithStartingUpdater:YES updaterDelegate:nil userDriverDelegate:delegate];

	NSMenuItem* item = [[NSMenuItem alloc] initWithTitle:CHECK_TITLE action:@selector(checkForUpdates:) keyEquivalent:@""];
	item.target = controller;
	delegate.menuItem = item;
	NSMenu* appMenu = [NSApp.mainMenu itemAtIndex:0].submenu;
	[appMenu insertItem:item atIndex:MIN(1, appMenu.numberOfItems)];
}
