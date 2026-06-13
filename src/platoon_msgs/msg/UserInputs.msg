bool request_list		# initiate joiningprocess and ask for list from server
bool reject_initiation       	# reject the initiation of joining process
bool confirm_handover     	# triggers transition from request initiated to joining
bool abort_joining		# abort joining --> State change to manual
bool confirm_takeover		# user confirmes to take over the controls
bool initiate_leaving		# triggers state transition from platooning to leaving
uint8 selected_lv_id		# ID of the LV of the platoon, that the user wants to join
