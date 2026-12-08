# Testing Steps for XRInterface Plugin

Created with the Valve Index controller, some adaptations may be needed for other HMDs.

## After opening ParaView:

 - Create a “Wavelet”, Apply
 - Set “Surface With Edges” representation
 - Set “RTData” as coloring array
 - Create a “Slice” on the Wavelet, Apply
   - This will hide the Wavelet, set it back to visible using the Pipeline Browser
 - Open “Time Manager” (View -> Time Manager)
 - In “Time Manager”, change the source from "Wavelet1" to "Slice1" in the first combo box
 - In “Time Manager”, click the “+” button to add a default animation for the Slice
 - Create a “Poly Line Source”, Apply
 - Load the “XRInterface” plugin

## After loading the plugin, in the dock panel:

 - Check “Base Station Visibility” (only if HMD uses base stations)
 - Choose “OpenVR” or “OpenXR” as runtime depending on what you are testing
 - Click “Send to XR”
 - Press “Show XR View” and check VR scene is visible in a desktop window

## After entering XR:

 - Check that the base stations are visible (only if HMD uses base stations, only with OpenVR)
 - Uncheck “Base Station Visibility” in ParaView and check they are not visible
 - Check actor translation (press “A” on both controllers and move them in the same direction simultaneously)
 - Check actor scaling (press “A” on both controllers and move them away from each other or close to each other simultaneously)
 - Check actor rotation (press “A” on both controllers then move one of them around the other, like a driving wheel)
 - Open menu (press right controller “B”)

## In the XR menu, in “Interaction” tab

 - “Right Trigger” combo box (“Orbit” is the default):
   - Check “Orbit” action: aim at the data, hold the trigger and sweep the ray (your POV orbits around the exact point at the end of the ray where interaction started, marked by a cyan pivot dot while the ray terminates at that point)
   - While orbiting, push a thumbstick forward/back (moves toward/away from the orbit point)
   - Release the trigger while aiming at the floor or open space, then orbit again (pivots strictly around the ray endpoint where interaction started rather than jumping to the data center)
   - Check “Pick” action (ray grab with 6-DOF dynamic attach: object follows ray and controller rotation delta; thumbstick forward/back pushes/pulls along ray, left/right spins around vertical axis)
   - Check “Grab” action (near grab when controller is inside object bounds, or ray grab at a distance, matching controller rotation delta)
   - Check “Probe” (pick a cell)
   - Check “Interactive Crop” (keep trigger pressed)
   - Check “Add Point to Source” (will automatically add to the poly line source, make sure it is selected in the pipeline view)
   - Check “Teleportation” (teleport with the ray, make sure that the ray intersect with the prop you want to teleport to)
   - Back to “Orbit” action
 - Push the right thumbstick left/right (snap turns 30° around your head)
 - Outside of the menu, switch to “Pick” or “Grab”, move and rotate the wavelet (verify rotation matches controller movement)
 - Press “Reset Actors Position“ (actors should come back to their position before picking)
 - Toggle and check “Interactive Ray” (ray should change color upon intersecting an actor)

## In the XR menu, in “Movement” tab

 - “Movement Style” combo box (“Flying” is the default):
   - Check “Flying” movement style (left joystick flies forward/back along the headset gaze direction and strafes left/right; right joystick up/down moves vertically up/down like Grounded, while left/right snap-turns)
   - Check “Grounded” movement style (left joystick for horizontal movement, right joystick for vertical movement)
 - Hold and drag any XR menu slider (“Movement speed”, “Position”, “Rotate about …”, “Plane Size”, “Value”) continuously while holding the trigger without any initial freeze
 - Press “Reset Camera” (actors must come back to center of the room)
 - Move away from your current position (check that the far floor/data remain visible without premature far clipping)
 - Save camera poses:
   - Click “Save Pose” (a new button should appear in the toolbar)
   - Move away from your current position (with joystick or by moving physically)
   - Click on button “1” (camera should be moved at the saved position)
   - Move away from your current position (with joystick or by moving physically)
   - Press the left trigger to load the saved position (camera should be moved at the saved position again)
   - Press “Clear” (all save poses should be removed)
   - Click “Save Pose” (to test state file later)

## In the XR menu, in “Environment” tab

 - Change “View Up” and check orientation change
 - Press one of “Scene Scale” buttons and check scaling change (recommended to test the smaller ones)
 - Toggle “Show Floor” (floor should disappear)

## In the XR menu, in “Widgets” tab

 - Press “Ruler”
 - Check that white cross marker is displayed at the tip of the right controller
 - Place two points with right trigger (should place distance info)
 - Press “Ruler” again
 - Toggle “Navigation Panel” (should appear above the left controller)
 - Press “Add Crop Plane” (should place a cyan clip widget in front)
 - Aim with the controller ray at the plane surface, border, or center sphere and drag (plane slides and tilts with controller delta; thumbstick forward/back pushes/pulls depth, left/right spins orientation); aim at the normal arrow to rotate direction in place
 - Toggle “Snap Crop Planes”
 - Grab the plane and move it slowly in a horizontal position (should snap)
 - Toggle “Hide Crop Planes” to ensure it hides the crop plane
 - Press “Remove All Crop Planes”
 - Press “Add Thick Crop” (should place a box widget in front)
 - Grab it and check that it moves with the controller
 - Toggle “Hide Crop Planes” to ensure it hides the thick crop
 - Press “Remove All Crop Planes”
 - Select the desktop “Slice1” in the Pipeline Browser and verify its single fixed-world-size plane is shown (no duplicate overlaid plane, no scaling with head angle) and can be aimed at, dragged, slid, and tilted live with the controller ray

## In the XR menu, in “Clip” tab

 - Select the wavelet (or an existing Clip/Slice) in the XR menu pipeline browser
 - Press “X” (a Clip filter is created and applied without Apply, a single orange fixed-world-size plane is shown with no duplicate)
 - Press “Y” and “Z” (the existing Clip filter updates in place without creating a second filter)
 - Hold and drag the “Position”, “Rotate about …” and “Plane Size” sliders continuously (clip and plane update live on the same filter; turning your head does not resize the plane)
 - Toggle “Invert”
 - Aim the controller ray at the plane surface, border frame, or center sphere to slide and tilt it across the object, or at the normal arrow to rotate its direction (clip updates live, sliders restart from the dragged plane)
 - Press “Align to Surface”, aim at the data and pull the trigger (plane goes through the point, along the surface normal)
 - Press “Slice” (replaces the Clip with a single Slice with the same plane), press “Slice” again (removed, wavelet visible again)
 - Toggle “Show Plane” to hide/show the section plane

## In the XR menu, in “Iso Surface” tab

 - With the wavelet selected, press “Iso Surface” (a Contour filter is created without Apply)
 - Move the “Value” slider (iso surface updates live), change “Contour By”
 - Press “Iso Surface” again (contour removed)
 - Select a source without point arrays (button disabled with a message)

## In the XR menu:

 - Hide the wavelet from the XR menu pipeline browser, so you can see the slice
 - Play slice animation from XR menu, test all buttons (goto begin/end, single step, play, loop)
 - Let the animation loop, and check that the animation is also played in Paraview Desktop view
 - Check that the loop button is synced between Paraview Desktop and the XR menu
 - Press “Exit XR” button and confirm XR is closed

## After exiting XR:

 - Save state file (.pvsm)
 - Exit ParaView
 - Relaunch ParaView
 - Load the “XRInterface” plugin
 - Load previous state file
 - Click “Send to XR”
 - Open menu (press right controller “B”)
 - Check that saved position is available in the combo box “Load Camera Pose”
