# B line update
Confirmed by project owner: top200 has opposed pure red/blue faces and four mixed faces. NVWA enables that model by default; explicit parameter false disables inference. No hardware execution authorized.

MEIC logo pixel observation: launch br_meic_logo.launch.xml, publish ordered original-image LogoCorners and matching CameraInfo; echo /br/vision/meic_logo_alignment. The quadrilateral diagonal intersection provides center, positive errors are right/down. Invalid or stale observations carry valid=false; sequence counts acquisitions, not UART transmissions. The node is a consumer of LogoCorners, not a detector. Serial V1 is unchanged pending STM32 field confirmation. No velocity output.

Three-plane fitting uses independent measured face interiors and geometric checks. Synthetic tests do not establish real millimetre accuracy.
