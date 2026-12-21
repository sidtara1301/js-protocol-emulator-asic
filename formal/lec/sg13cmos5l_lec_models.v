// Auto-generated from formal/lec/sg13cmos5l_stdcell.v (USE_POWER_PINS & specify stripped)
// Physical cells stubbed; ihp_mux2/ihp_mux4 expanded from PDK UDP tables;
// sg13cmos5l_dfrbpq_1 mapped to clean async-reset behavioral FF.

module sg13cmos5l_a21o_1 (X, A1, A2, B1
		      
		     );
	
	output X;
	input A1, A2, B1;
	


    
    wire raw_X;

	
	wire int_fwire_0;

	and (int_fwire_0, A1, A2);
	or (raw_X, int_fwire_0, B1);

	

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_a21o_2 (X, A1, A2, B1
		      
		     );
		
	output X;
	input A1, A2, B1;
	


    
    wire raw_X;

	

	wire int_fwire_0;

	and (int_fwire_0, A1, A2);
	or (raw_X, int_fwire_0, B1);
        
	

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_a21oi_1 (Y, A1, A2, B1
		       
		      );
		
	output Y;
	input A1, A2, B1;
	


    
    wire raw_Y;

	

	wire int_fwire_0, int_fwire_1;

	and (int_fwire_0, A1, A2);
	or (int_fwire_1, int_fwire_0, B1);
	not (raw_Y, int_fwire_1);
        
	

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_a21oi_2 (Y, A1, A2, B1
		       
                      );
		
	output Y;
	input A1, A2, B1;
	


    
    wire raw_Y;

	

	wire int_fwire_0, int_fwire_1;

	and (int_fwire_0, A1, A2);
	or (int_fwire_1, int_fwire_0, B1);
	not (raw_Y, int_fwire_1);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_a221oi_1 (Y, A1, A2, B1, B2, C1
		        );
		
	output Y;
	input A1, A2, B1, B2, C1;
	


    
    wire raw_Y;

	

	wire int_fwire_0, int_fwire_1, int_fwire_2;

	and (int_fwire_0, B1, B2);
	and (int_fwire_1, A1, A2);
	or (int_fwire_2, int_fwire_1, int_fwire_0, C1);
	not (raw_Y, int_fwire_2);
        
	

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_a22oi_1 (Y, A1, A2, B1, B2
		       
		      );
		
	output Y;
	input A1, A2, B1, B2;
	


    
    wire raw_Y;

	

	wire int_fwire_0, int_fwire_1, int_fwire_2;

	and (int_fwire_0, B1, B2);
	and (int_fwire_1, A1, A2);
	or (int_fwire_2, int_fwire_1, int_fwire_0);
	not (raw_Y, int_fwire_2);
        
	

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_and2_1 (X, A, B
		      
		      );
		
	output X;
	input A, B;
	


    
    wire raw_X;

	

	and (raw_X, A, B);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_and3_1 (X, A, B, C
		      
		     );
		
	output X;
	input A, B, C;
	


    
    wire raw_X;

	

	and (raw_X, A, B, C);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_and3_2 (X, A, B, C
		      
		     );
		
	output X;
	input A, B, C;
	


    
    wire raw_X;

	

	and (raw_X, A, B, C);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_and4_1 (X, A, B, C, D
		      
		     );
		
	output X;
	input A, B, C, D;
	


    
    wire raw_X;

	

	and (raw_X, A, B, C, D);

	

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_antennanp (A
			 
			);
    input A;
endmodule

module sg13cmos5l_buf_1 (X, A
		     
		    );
		
	output X;
	input A;
	


    
    wire raw_X;

	

	buf (raw_X, A);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_buf_16 (X, A
		      
		     );
		
	output X;
	input A;
	


    
    wire raw_X;

	

	buf (raw_X, A);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_buf_2 (X, A
		     
		    );
		
	output X;
	input A;
	


    
    wire raw_X;

	

	buf (raw_X, A);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_buf_4 (X, A
		     
		    );
		
	output X;
	input A;
	


    
    wire raw_X;

	

	buf (raw_X, A);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_buf_8 (X, A
		     
		    );
		
	output X;
	input A;
	


    
    wire raw_X;

	

	buf (raw_X, A);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_decap_4 (
		       
		      );

endmodule

module sg13cmos5l_decap_8 (
		       
		      );

endmodule

module sg13cmos5l_dfrbpq_1 (Q, CLK, D, RESET_B);
    output reg Q;
    input CLK, D, RESET_B;
    always @(posedge CLK or negedge RESET_B) begin
        if (!RESET_B) Q <= 1'b0;
        else          Q <= D;
    end
endmodule

module sg13cmos5l_dlygate4sd3_1 (X, A
			     
			    );
		
	output X;
	input A;
	


    
    wire raw_X;

	

	buf (raw_X, A);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_fill_1 ();

endmodule

module sg13cmos5l_fill_2 ();

endmodule

module sg13cmos5l_inv_1 (Y, A
		     
		    );

	output Y;
	input A;
	


    
    wire raw_Y;

	

	not (raw_Y, A);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_inv_2 (Y, A
		     
		    );
		
	output Y;
	input A;
	


    
    wire raw_Y;

	

	not (raw_Y, A);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_inv_4 (Y, A
		     
		    );
		
	output Y;
	input A;
	


    
    wire raw_Y;

	

	not (raw_Y, A);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_mux2_1 (X, A0, A1, S
		      
		     );
		
	output X;
	input A0, A1, S;
	


    
    wire raw_X;

	

	assign raw_X = (!S) ? A0 : (S) ? A1 : 1'b0;

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_mux2_2 (X, A0, A1, S
		      
		     );
		
	output X;
	input A0, A1, S;
	


    
    wire raw_X;

	

	assign raw_X = (!S) ? A0 : (S) ? A1 : 1'b0;

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_mux4_1 (X, A0, A1, A2, A3, S0, S1
		      
		     );
		
	output X;
	input A0, A1, A2, A3, S0, S1;
	


    
    wire raw_X;

	

	assign raw_X = (!S0 && !S1) ? A0 : (!S0 && S1) ? A2 : (S0 && !S1) ? A1 : (S0 && S1) ? A3 : 1'b0;

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_nand2_1 (Y, A, B
		       
		      );
		
	output Y;
	input A, B;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	and (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nand2_2 (Y, A, B
		       
		      );
		
	output Y;
	input A, B;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	and (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nand2b_1 (Y, A_N, B
		        
		       );
		
	output Y;
	input A_N, B;
	


    
    wire raw_Y;

	

	wire A_N__bar, int_fwire_0;

	not (A_N__bar, A_N);
	and (int_fwire_0, A_N__bar, B);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nand2b_2 (Y, A_N, B
		        
		       );
		
	output Y;
	input A_N, B;
	


    
    wire raw_Y;

	

	wire A_N__bar, int_fwire_0;

	not (A_N__bar, A_N);
	and (int_fwire_0, A_N__bar, B);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nand3_1 (Y, A, B, C
		       
		      );
		
	output Y;
	input A, B, C;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	and (int_fwire_0, A, B, C);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nand3b_1 (Y, A_N, B, C
		        
		       );
		
	output Y;
	input A_N, B, C;
	


    
    wire raw_Y;

	

	wire A_N__bar, int_fwire_0;

	not (A_N__bar, A_N);
	and (int_fwire_0, A_N__bar, B, C);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nand4_1 (Y, A, B, C, D
		       
		      );
		
	output Y;
	input A, B, C, D;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	and (int_fwire_0, A, B, C, D);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor2_1 (Y, A, B
		      
		     );
		
	output Y;
	input A, B;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	or (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor2_2 (Y, A, B
		      
		     );
		
	output Y;
	input A, B;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	or (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor2b_1 (Y, A, B_N
		       
		      );
		
	output Y;
	input A, B_N;
	


    
    wire raw_Y;

	

	wire B_N__bar, int_fwire_0;

	not (B_N__bar, B_N);
	or (int_fwire_0, A, B_N__bar);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor2b_2 (Y, A, B_N
		       
		      );
		
	output Y;
	input A, B_N;
	


    
    wire raw_Y;

	

	wire B_N__bar, int_fwire_0;

	not (B_N__bar, B_N);
	or (int_fwire_0, A, B_N__bar);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor3_1 (Y, A, B, C
		      
		     );
		
	output Y;
	input A, B, C;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	or (int_fwire_0, A, B, C);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor3_2 (Y, A, B, C
		      
		     );
		
	output Y;
	input A, B, C;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	or (int_fwire_0, A, B, C);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor4_1 (Y, A, B, C, D
		      
		     );
		
	output Y;
	input A, B, C, D;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	or (int_fwire_0, A, B, C, D);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_nor4_2 (Y, A, B, C, D
		      
		     );
		
	output Y;
	input A, B, C, D;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	or (int_fwire_0, A, B, C, D);
	not (raw_Y, int_fwire_0);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_o21ai_1 (Y, A1, A2, B1
		       
		      );
		
	output Y;
	input A1, A2, B1;
	


    
    wire raw_Y;

	

	wire int_fwire_0, int_fwire_1;

	or (int_fwire_0, A1, A2);
	and (int_fwire_1, int_fwire_0, B1);
	not (raw_Y, int_fwire_1);

        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_or2_1 (X, A, B
		     
		    );
		
	output X;
	input A, B;
	


    
    wire raw_X;

	

	or (raw_X, A, B);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_or3_1 (X, A, B, C
		     
		    );
		
	output X;
	input A, B, C;
	


    
    wire raw_X;

	

	or (raw_X, A, B, C);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_or4_1 (X, A, B, C, D
		     
		    );
		
	output X;
	input A, B, C, D;
	


    
    wire raw_X;

	

	or (raw_X, A, B, C, D);

        

	
    

    buf (X, raw_X);


    

endmodule

module sg13cmos5l_tiehi (L_HI
		     
		    );
		
	output L_HI;
	


    
    wire raw_L_HI;

	

	buf (raw_L_HI, 1'b1);

        

	
    

    buf (L_HI, raw_L_HI);


    

endmodule

module sg13cmos5l_tielo (L_LO
		     
		    );
		
	output L_LO;
	


    
    wire raw_L_LO;

	

	buf (raw_L_LO, 1'b0);

        

	
    

    buf (L_LO, raw_L_LO);


    

endmodule

module sg13cmos5l_xnor2_1 (Y, A, B
		       
		      );
		
	output Y;
	input A, B;
	


    
    wire raw_Y;

	

	wire int_fwire_0;

	xor (int_fwire_0, A, B);
	not (raw_Y, int_fwire_0);
        
        

	
    

    buf (Y, raw_Y);


    

endmodule

module sg13cmos5l_xor2_1 (X, A, B
		      
		     );
		
	output X;
	input A, B;
	


    
    wire raw_X;

	

	xor (raw_X, A, B);

        

	
    

    buf (X, raw_X);


    

endmodule

